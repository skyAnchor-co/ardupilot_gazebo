#include "SaRadar.hpp"

namespace sa
{

void SaRadar::setWorldPose(gz::math::Pose3d pose) 
{
    m_worldPose = pose;
}

gz::math::Pose3d SaRadar::getWorldPose()
{
    return m_worldPose;
}


} // namespace sa