#include "comm/SaWebSocketServer.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <iostream>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <openssl/evp.h>
#include <openssl/sha.h>
#include <sys/socket.h>
#include <unistd.h>

namespace sa
{

namespace
{

// RFC 6455 section 1.3: appended to the client key before hashing.
const std::string kWebSocketGuid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

// Larger requests or frames are not something ARC Web sends; the client is dropped.
const std::size_t kMaxHandshakeBytes = 8192;
const std::size_t kMaxFrameBytes = 65536;

const std::uint8_t kOpcodeBinary = 0x2;
const std::uint8_t kOpcodeClose = 0x8;
const std::uint8_t kOpcodePing = 0x9;
const std::uint8_t kOpcodePong = 0xA;

// Sec-WebSocket-Accept = base64(SHA1(key + GUID)).
std::string acceptKey(const std::string& clientKey)
{
    const std::string input = clientKey + kWebSocketGuid;
    unsigned char digest[SHA_DIGEST_LENGTH];
    SHA1(reinterpret_cast<const unsigned char*>(input.data()), input.size(), digest);

    unsigned char encoded[4 * ((SHA_DIGEST_LENGTH + 2) / 3) + 1];
    const int len = EVP_EncodeBlock(encoded, digest, SHA_DIGEST_LENGTH);
    return std::string(reinterpret_cast<const char*>(encoded), static_cast<std::size_t>(len));
}

// Value of an HTTP header (name matched case-insensitively), empty when missing.
std::string headerValue(const std::string& request, const std::string& lowerName)
{
    std::string lower = request;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    const std::string key = "\r\n" + lowerName + ":";
    const std::size_t start = lower.find(key);
    if (start == std::string::npos)
    {
        return "";
    }
    std::size_t begin = start + key.size();
    const std::size_t end = request.find("\r\n", begin);
    while (begin < end && request[begin] == ' ')
    {
        ++begin;
    }
    std::size_t last = end;
    while (last > begin && request[last - 1] == ' ')
    {
        --last;
    }
    return request.substr(begin, last - begin);
}

} // namespace


SaWebSocketServer::SaWebSocketServer(std::uint16_t port) : m_port(port)
{
    if (openListener())
    {
        std::cout << "SaWebSocketServer: listening on ws://127.0.0.1:" << m_port << std::endl;
    }
}

SaWebSocketServer::~SaWebSocketServer()
{
    closeClient(nullptr);
    if (m_listenFd >= 0)
    {
        ::close(m_listenFd);
        m_listenFd = -1;
    }
}

void SaWebSocketServer::send(const std::vector<std::uint8_t>& bytes)
{
    if (m_listenFd < 0)
    {
        return;
    }
    if (m_state == ClientState::None)
    {
        acceptClient();
    }
    if (m_state == ClientState::Handshake)
    {
        readHandshake();
    }
    if (m_state == ClientState::Open)
    {
        readFrames();
    }
    if ((m_state == ClientState::Open) && !bytes.empty())
    {
        sendFrame(kOpcodeBinary, bytes.data(), bytes.size());
    }
}

bool SaWebSocketServer::openListener()
{
    m_listenFd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
    if (m_listenFd < 0)
    {
        std::cerr << "SaWebSocketServer: socket() failed, errno " << errno << std::endl;
        return false;
    }
    // Allows a restart while the previous socket of this port is still in TIME_WAIT.
    const int reuse = 1;
    ::setsockopt(m_listenFd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(m_port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if ((::bind(m_listenFd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) || (::listen(m_listenFd, 1) != 0))
    {
        std::cerr << "SaWebSocketServer: cannot listen on port " << m_port << ", errno " << errno << " (port in use?)" << std::endl;
        ::close(m_listenFd);
        m_listenFd = -1;
        return false;
    }
    return true;
}

void SaWebSocketServer::acceptClient()
{
    const int fd = ::accept4(m_listenFd, nullptr, nullptr, SOCK_NONBLOCK);
    if (fd < 0)
    {
        return; // nobody is connecting (EAGAIN)
    }
    m_clientFd = fd;
    m_state = ClientState::Handshake;
    m_rx.clear();
}

void SaWebSocketServer::readHandshake()
{
    if (!receiveAvailable())
    {
        closeClient("connection closed during handshake");
        return;
    }
    const std::string request(m_rx.begin(), m_rx.end());
    const std::size_t headerEnd = request.find("\r\n\r\n");
    if (headerEnd == std::string::npos)
    {
        if (m_rx.size() > kMaxHandshakeBytes)
        {
            closeClient("handshake too long");
        }
        return; // wait for the rest of the request
    }

    const std::string key = headerValue(request.substr(0, headerEnd + 2), "sec-websocket-key");
    if (key.empty())
    {
        closeClient("not a WebSocket request");
        return;
    }
    const std::string response = "HTTP/1.1 101 Switching Protocols\r\n"
                                 "Upgrade: websocket\r\n"
                                 "Connection: Upgrade\r\n"
                                 "Sec-WebSocket-Accept: " + acceptKey(key) + "\r\n\r\n";
    if (!writeAll(reinterpret_cast<const std::uint8_t*>(response.data()), response.size()))
    {
        closeClient("handshake write failed");
        return;
    }
    // Bytes after the request already belong to the first frames.
    m_rx.erase(m_rx.begin(), m_rx.begin() + static_cast<std::ptrdiff_t>(headerEnd + 4));
    m_state = ClientState::Open;
    std::cout << "SaWebSocketServer: client connected" << std::endl;
}

void SaWebSocketServer::readFrames()
{
    if (!receiveAvailable())
    {
        closeClient("client disconnected");
        return;
    }

    // Client frames: FIN/opcode byte, MASK/length byte, extended length, 4-byte mask, payload.
    while (m_rx.size() >= 2)
    {
        const std::uint8_t opcode = m_rx[0] & 0x0F;
        const bool masked = (m_rx[1] & 0x80) != 0;
        std::uint64_t len = m_rx[1] & 0x7F;
        std::size_t header = 2;
        if (len == 126)
        {
            if (m_rx.size() < 4)
            {
                return;
            }
            len = (static_cast<std::uint64_t>(m_rx[2]) << 8) | m_rx[3];
            header = 4;
        }
        else if (len == 127)
        {
            if (m_rx.size() < 10)
            {
                return;
            }
            len = 0;
            for (std::size_t i = 2; i < 10; ++i)
            {
                len = (len << 8) | m_rx[i];
            }
            header = 10;
        }
        if (len > kMaxFrameBytes)
        {
            closeClient("frame too large");
            return;
        }
        const std::size_t maskOffset = header;
        if (masked)
        {
            header += 4;
        }
        const std::size_t frameSize = header + static_cast<std::size_t>(len);
        if (m_rx.size() < frameSize)
        {
            return; // wait for the rest of the frame
        }

        if (opcode == kOpcodeClose)
        {
            sendFrame(kOpcodeClose, nullptr, 0);
            closeClient("client closed the connection");
            return;
        }
        if (opcode == kOpcodePing)
        {
            std::vector<std::uint8_t> payload(m_rx.begin() + static_cast<std::ptrdiff_t>(header),
                                              m_rx.begin() + static_cast<std::ptrdiff_t>(frameSize));
            for (std::size_t i = 0; masked && (i < payload.size()); ++i)
            {
                payload[i] ^= m_rx[maskOffset + (i % 4)];
            }
            if (!sendFrame(kOpcodePong, payload.data(), payload.size()))
            {
                return;
            }
        }
        if (opcode == kOpcodeBinary)
        {
            // MAVLink from ARC Web: client frames are masked, keep the unmasked payload.
            for (std::size_t i = 0; i < static_cast<std::size_t>(len); ++i)
            {
                const std::uint8_t mask = masked ? m_rx[maskOffset + (i % 4)] : 0;
                m_received.push_back(m_rx[header + i] ^ mask);
            }
        }
        m_rx.erase(m_rx.begin(), m_rx.begin() + static_cast<std::ptrdiff_t>(frameSize));
    }
}

bool SaWebSocketServer::sendFrame(std::uint8_t opcode, const std::uint8_t* payload, std::size_t len)
{
    // Server frames are not masked: FIN + opcode, then the payload length.
    std::vector<std::uint8_t> frame;
    frame.reserve(len + 10);
    frame.push_back(static_cast<std::uint8_t>(0x80 | opcode));
    if (len < 126)
    {
        frame.push_back(static_cast<std::uint8_t>(len));
    }
    else if (len <= 0xFFFF)
    {
        frame.push_back(126);
        frame.push_back(static_cast<std::uint8_t>(len >> 8));
        frame.push_back(static_cast<std::uint8_t>(len & 0xFF));
    }
    else
    {
        frame.push_back(127);
        for (int shift = 56; shift >= 0; shift -= 8)
        {
            frame.push_back(static_cast<std::uint8_t>((static_cast<std::uint64_t>(len) >> shift) & 0xFF));
        }
    }
    frame.insert(frame.end(), payload, payload + len);

    if (!writeAll(frame.data(), frame.size()))
    {
        // A partly written frame would corrupt the stream, so the client is dropped.
        closeClient("client is not reading, dropped");
        return false;
    }
    return true;
}

bool SaWebSocketServer::writeAll(const std::uint8_t* data, std::size_t len)
{
    std::size_t sent = 0;
    while (sent < len)
    {
        // MSG_NOSIGNAL: a closed browser tab must not kill Gazebo with SIGPIPE.
        const ssize_t n = ::send(m_clientFd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0)
        {
            return false; // error, or the socket buffer is full (EAGAIN)
        }
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

bool SaWebSocketServer::receiveAvailable()
{
    std::uint8_t chunk[4096];
    while (true)
    {
        const ssize_t n = ::recv(m_clientFd, chunk, sizeof(chunk), 0);
        if (n > 0)
        {
            m_rx.insert(m_rx.end(), chunk, chunk + n);
            continue;
        }
        if (n == 0)
        {
            return false; // orderly shutdown by the client
        }
        return (errno == EAGAIN) || (errno == EWOULDBLOCK) || (errno == EINTR);
    }
}

void SaWebSocketServer::closeClient(const char* reason)
{
    if (m_clientFd >= 0)
    {
        ::close(m_clientFd);
        m_clientFd = -1;
        if (reason != nullptr)
        {
            std::cout << "SaWebSocketServer: " << reason << std::endl;
        }
    }
    m_state = ClientState::None;
    m_rx.clear();
}

std::vector<std::uint8_t> SaWebSocketServer::takeReceived()
{
    std::vector<std::uint8_t> received;
    received.swap(m_received);
    return received;
}

} // namespace sa
