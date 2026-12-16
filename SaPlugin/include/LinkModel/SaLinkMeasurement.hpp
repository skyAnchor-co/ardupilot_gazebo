#pragma once

#include <cstdint>

// SaLinkMeasurement.hpp
struct SaLinkMeasurement
{
    std::uint8_t remoteId;
    bool detected;
    double rangeM;
    double azimuthDeg;     // 0 for now: the link model has no angles yet
    double elevationDeg;   // as above
    double snrDb;
    // Polarisation as measured by an anchor on its antennas tx1..tx3 (sent to the primary over RFC).
    // Meaningful only when the measuring (local) radar is an anchor.
    double tx2MinusTx1Db;
    double tx3MinusTx1Db;
};