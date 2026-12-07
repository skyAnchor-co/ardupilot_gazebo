#pragma once

#include <gz/math/Pose3.hh>


namespace sa
{


class SaRadar
{
public:
    virtual ~SaRadar() = default;


    void setWorldPose(gz::math::Pose3d pose);
    gz::math::Pose3d getWorldPose();


protected:
    SaRadar() = default;

private:
    gz::math::Pose3d m_worldPose;
};


} // namespace sa