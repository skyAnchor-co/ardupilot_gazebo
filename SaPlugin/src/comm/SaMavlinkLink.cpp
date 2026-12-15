#include "LinkModel/SaMavlinkLink.hpp"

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
    if (bytes.empty() || !connectIfNeeded())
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

void SaMavlinkLink::closeSocket()
{
    if (m_fd >= 0)
    {
        ::close(m_fd);
        m_fd = -1;
    }
}

} // namespace sa