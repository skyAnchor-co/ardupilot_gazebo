#pragma once

#include <cstdint>
#include <vector>

#include "comm/SaByteSink.hpp"

namespace sa
{

// TCP client to an ArduPilot SITL serial port (the UART between the radar and the flight controller).
class SaMavlinkLink : public SaByteSink
{
public:
    explicit SaMavlinkLink(std::uint16_t port);
    ~SaMavlinkLink() override;

    SaMavlinkLink(const SaMavlinkLink&) = delete;
    SaMavlinkLink& operator=(const SaMavlinkLink&) = delete;

    // Sends all bytes; connects first if needed. Drops the data when SITL is not reachable.
    void send(const std::vector<std::uint8_t>& bytes) override;

private:
    bool connectIfNeeded();
    void closeSocket();

    std::uint16_t m_port;
    int m_fd {-1};
};

} // namespace sa