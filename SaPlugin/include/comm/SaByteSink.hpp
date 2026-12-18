#pragma once

#include <cstdint>
#include <vector>

namespace sa
{

// MAVLink byte link of the radar (the UART on the real device).
// SaSky sends the same bytes to every sink once per simulation step and passes
// what each sink received to the radar.
class SaByteSink
{
public:
    virtual ~SaByteSink() = default;

    // Called once per simulation step, also with no bytes, so the sink can do its
    // connection housekeeping. Must not block the simulation.
    virtual void send(const std::vector<std::uint8_t>& bytes) = 0;


    // Bytes received since the last call (e.g. MAVLink requests from ARC Web).
    // Called once per simulation step, after send(). Default: the sink receives nothing.
    virtual std::vector<std::uint8_t> takeReceived() { return {}; }
};

} // namespace sa
