#include "SaRadar.hpp"

namespace sa
{

SaRadar::SaRadar(std::unique_ptr<SaLinkModel> linkModel)
{
    m_linkModel = std::move(linkModel);
}

void SaRadar::setWorldPose(gz::math::Pose3d pose)
{
    m_worldPose = pose;
}

const gz::math::Pose3d SaRadar::getWorldPose() const
{
    return m_worldPose;
}

SaLinkMeasurement SaRadar::measureLink(const SaRadar& remote, const std::uint8_t id)
{
    SaLinkMeasurement measurement = m_linkModel->measure(m_worldPose, remote.getWorldPose(), id);
    return measurement;
}

} // namespace sa