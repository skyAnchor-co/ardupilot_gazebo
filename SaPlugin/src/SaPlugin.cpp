#include "SaPlugin.hpp"

#include <chrono>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <iostream>

#include "LinkModel/SaSimpleLink.hpp"


namespace sa
{

SaPlugin::SaPlugin() = default;


void SaPlugin::PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager& ecm)
{
    if (info.paused)
        return;

    const std::chrono::milliseconds timeMs = std::chrono::duration_cast<std::chrono::milliseconds>(info.simTime);
    if (timeMs - m_lastSample < std::chrono::milliseconds {100})
        return;
    m_lastSample = timeMs;

    if (!initDevices(ecm))
    {
        return;
    }
    updateSkyPoses(ecm);
    updateAnchorPoses(ecm);

    for (SimulatedRadar_s<SaAnchor>& anchor : m_secondaries)
    {
        m_primary->radar.procesAnchor(anchor.radar);
        SaLinkMeasurement measurement = m_primary->radar.getMeasurement(anchor.radar.getId());
        // if (timeMs.count() % 1000 == 0)
        // {
        //     std::cout << "  id=" << static_cast<int>(measurement.remoteId) << " r=" << measurement.rangeM << " snr=" << measurement.snrDb << std::endl;
        // }
    }
    int stat = m_primary->radar.step(timeMs.count());
    // if (timeMs.count() % 1000 == 0)
    // {
    //     std::cout << stat << std::endl;
    // }
}


bool SaPlugin::initDevices(const gz::sim::EntityComponentManager& ecm)
{
    if (m_primary.has_value() && m_secondaries.size() >= 3)
    {
        return true;
    }
    else
    {
        m_primary.reset();
        m_secondaries.clear();

        std::unordered_set<gz::sim::Entity> matches = gz::sim::entitiesFromScopedName("landing_pad::secondary_0_link", ecm);
        if (matches.size() != 1)
        {
            return false;
        }
        m_secondaries.push_back(SimulatedRadar_s<SaAnchor> {.linkEntity = *matches.begin(), .radar = SaAnchor(std::make_unique<SaSimpleLink>(SaSimpleLinkParams{}, 101), 0)});

        matches = gz::sim::entitiesFromScopedName("landing_pad::secondary_1_link", ecm);
        if (matches.size() != 1)
        {
            return false;
        }
        m_secondaries.push_back(SimulatedRadar_s<SaAnchor> {.linkEntity = *matches.begin(), .radar = SaAnchor(std::make_unique<SaSimpleLink>(SaSimpleLinkParams{}, 102), 1)});

        matches = gz::sim::entitiesFromScopedName("landing_pad::secondary_2_link", ecm);
        if (matches.size() != 1)
        {
            return false;
        }
        m_secondaries.push_back(SimulatedRadar_s<SaAnchor> {.linkEntity = *matches.begin(), .radar = SaAnchor(std::make_unique<SaSimpleLink>(SaSimpleLinkParams{}, 103), 2)});

        updateAnchorPoses(ecm);
        matches = gz::sim::entitiesFromScopedName("iris_with_gimbal::iris_with_standoffs::base_link", ecm);
        if (matches.size() != 1)
        {
            return false;
        }
        m_primary = SimulatedRadar_s<SaSky> {.linkEntity = *matches.begin(), .radar = SaSky(std::make_unique<SaSimpleLink>(SaSimpleLinkParams{}, 100), secPos2Config(), 5762, 8765)};
        updateSkyPoses(ecm);

        return true;
    }
}


void SaPlugin::updateAnchorPoses(const gz::sim::EntityComponentManager& ecm)
{
    for (auto& r : m_secondaries)
    {
        r.radar.setWorldPose(gz::sim::worldPose(r.linkEntity, ecm));
    }
}

void SaPlugin::updateSkyPoses(const gz::sim::EntityComponentManager& ecm)
{
    m_primary->radar.setWorldPose(gz::sim::worldPose(m_primary->linkEntity, ecm));
}

std::string SaPlugin::secPos2Config(void)
{
    std::string config;
    gz::math::Vector3d p1 = m_secondaries[0].radar.getWorldPose().Pos();
    gz::math::Vector3d p2 = m_secondaries[1].radar.getWorldPose().Pos();
    gz::math::Vector3d p3 = m_secondaries[2].radar.getWorldPose().Pos();

    //const gz::math::Vector3d centroid = (p1 + p2 + p3) / 3.0; // middle of triangle
    const gz::math::Vector3d centroid = p2; //Centre in p2


    config = "0," + std::to_string(-(p1.X() - centroid.X())) + "," + std::to_string(p1.Y() - centroid.Y()) + "," + std::to_string(p1.Z() - centroid.Z());
    config = config + "*1," + std::to_string(-(p2.X() - centroid.X())) + "," + std::to_string(p2.Y() - centroid.Y()) + "," + std::to_string(p2.Z() - centroid.Z());
    config = config + "*2," + std::to_string(-(p3.X() - centroid.X())) + "," + std::to_string(p3.Y() - centroid.Y()) + "," + std::to_string(p3.Z() - centroid.Z());

    return config;
}

} // namespace sa

GZ_ADD_PLUGIN(sa::SaPlugin, gz::sim::System, gz::sim::ISystemPostUpdate)