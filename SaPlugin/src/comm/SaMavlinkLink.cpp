#include "comm/SaMavlinkLink.hpp"

#include <cerrno>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace sa
{

SaMavlinkLink::SaMavlinkLink(std::uint16_t port) : m_port(port) {}

SaMavlinkLink::~SaMavlinkLink()
{
    closeSocket();
}

void SaMavlinkLink::send(const std::vector<std::uint8_t>& bytes)
{
    if (!connectIfNeeded())
    {
        return;
    }
    if (!receiveAvailable())
    {
        closeSocket(); // reconnect on the next call
        return;
    }
    if (bytes.empty())
    {
        return;
    }
    // MSG_NOSIGNAL: a closed SITL must not kill Gazebo with SIGPIPE.
    const ssize_t sent = ::send(m_fd, bytes.data(), bytes.size(), MSG_NOSIGNAL);
    if (sent != static_cast<ssize_t>(bytes.size()))
    {
        closeSocket(); // reconnect on the next call
    }
}

bool SaMavlinkLink::connectIfNeeded()
{
    if (m_fd >= 0)
    {
        return true;
    }
    m_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (m_fd < 0)
    {
        return false;
    }
    sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(m_port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::connect(m_fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0)
    {
        closeSocket(); // SITL not listening yet
        return false;
    }
    return true;
}

bool SaMavlinkLink::receiveAvailable()
{
    std::uint8_t chunk[4096];
    while (true)
    {
        // MSG_DONTWAIT: the socket is blocking for connect(), but reading must not stop Gazebo.
        const ssize_t n = ::recv(m_fd, chunk, sizeof(chunk), MSG_DONTWAIT);
        if (n > 0)
        {
            m_received.insert(m_received.end(), chunk, chunk + n);
            continue;
        }
        if (n == 0)
        {
            return false; // SITL closed the connection
        }
        return (errno == EAGAIN) || (errno == EWOULDBLOCK) || (errno == EINTR);
    }
}

std::vector<std::uint8_t> SaMavlinkLink::takeReceived()
{
    std::vector<std::uint8_t> received;
    received.swap(m_received);
    return received;
}

void SaMavlinkLink::closeSocket()
{
    if (m_fd >= 0)
    {
        ::close(m_fd);
        m_fd = -1;
    }
}

} // namespace sa