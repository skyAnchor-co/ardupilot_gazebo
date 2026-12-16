#pragma once

#include <cstdint>
#include <gz/math/Pose3.hh>


#include "LinkModel/SaLinkMeasurement.hpp"


class SaLinkModel
{
public:
    SaLinkModel()          = default;
    virtual ~SaLinkModel() = default;

    virtual SaLinkMeasurement measure(const gz::math::Pose3d &localPose, const gz::math::Pose3d &remotePose, std::uint8_t remoteId) = 0;

protected:
    // Power received by a linear antenna rotated by angleRad against the transmitter [dB].
    // Floored at -30 dB: a real antenna never reaches a perfect null.
    static double linearAntennaGainDb(double angleRad);

private:

};