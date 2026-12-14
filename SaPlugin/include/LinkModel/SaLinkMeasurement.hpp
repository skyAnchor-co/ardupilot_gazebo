#pragma once

#include <cstdint>

// SaLinkMeasurement.hpp
struct SaLinkMeasurement
{
    std::uint8_t remoteId;
    bool detected;
    double rangeM;
    double azimuthDeg;     // na razie 0 – czekamy na konwencję osi z firmware
    double elevationDeg;   // j.w.
    double snrDb;
};