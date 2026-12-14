#pragma once

#include <gz/math/Pose3.hh>
#include <memory>

#include "LinkModel/SaLinkModel.hpp"


namespace sa
{


class SaRadar
{
public:
    virtual ~SaRadar() = default;

    SaLinkMeasurement measureLink(const SaRadar &remote, const std::uint8_t id);
    void setWorldPose(gz::math::Pose3d pose);
    const gz::math::Pose3d getWorldPose() const;


protected:
    explicit SaRadar(std::unique_ptr<SaLinkModel> linkModel);
    SaRadar(SaRadar&&) = default;
    SaRadar& operator=(SaRadar&&) = default;

private:
    gz::math::Pose3d m_worldPose;
    std::unique_ptr<SaLinkModel> m_linkModel;
};


} // namespace sa