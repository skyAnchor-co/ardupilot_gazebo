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

private:

};