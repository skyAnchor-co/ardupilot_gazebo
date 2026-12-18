#pragma once

#include <cstdint>
#include <vector>

#include "comm/SaByteSink.hpp"

namespace sa
{

// TCP client to an ArduPilot SITL serial port (the UART between the radar and the flight controller).
// What SITL sends (HEARTBEAT, ATTITUDE, forwarded requests) is returned by takeReceived().
class SaMavlinkLink : public SaByteSink
{
public:
    explicit SaMavlinkLink(std::uint16_t port);
    ~SaMavlinkLink() override;

    SaMavlinkLink(const SaMavlinkLink&) = delete;
    SaMavlinkLink& operator=(const SaMavlinkLink&) = delete;

    // Connects if needed, reads what SITL sent, then sends all bytes.
    // Drops the data when SITL is not reachable.
    void send(const std::vector<std::uint8_t>& bytes) override;

    // Bytes received from SITL since the last call. A MAVLink frame may be split between calls.
    std::vector<std::uint8_t> takeReceived() override;

private:
    bool connectIfNeeded();
    // Appends everything SITL has sent to m_received, without blocking. Returns false when SITL is gone.
    bool receiveAvailable();
    void closeSocket();

    std::uint16_t m_port;
    int m_fd {-1};
    std::vector<std::uint8_t> m_received; // bytes from SITL, until takeReceived()
};

} // namespace sa