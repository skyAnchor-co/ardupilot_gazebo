#pragma once

#include <cstdint>
#include <vector>

namespace sa
{

// Destination of the MAVLink byte stream produced by the radar (the UART on the real device).
// SaSky sends the same bytes to every sink once per simulation step.
class SaByteSink
{
public:
    virtual ~SaByteSink() = default;

    // Called once per simulation step, also with no bytes, so the sink can do its
    // connection housekeeping. Must not block the simulation.
    virtual void send(const std::vector<std::uint8_t>& bytes) = 0;
};

} // namespace sa
