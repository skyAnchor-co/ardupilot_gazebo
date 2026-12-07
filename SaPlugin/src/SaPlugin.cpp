#include "SaPlugin.hpp"

#include <chrono>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <iostream>


namespace sa
{

SaPlugin::SaPlugin() = default;


void SaPlugin::PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager& ecm)
{
    if (info.paused)
        return;

    const std::chrono::milliseconds timeMs = std::chrono::duration_cast<std::chrono::milliseconds>(info.simTime);
    if (timeMs - m_lastSample < std::chrono::milliseconds {500})
        return;
    m_lastSample = timeMs;

    if (!initDevices(ecm))
    {
        return;
    }
    updateDevicesState(ecm);


std::cout << "[SA] t=" << timeMs.count() << " ms"
          << "  primary=[" << m_primary->radar.getWorldPose().Pos() << "]"
          << "  d0=" << m_primary->radar.getWorldPose().Pos().Distance(m_secondaries[0].radar.getWorldPose().Pos())
          << "  d1=" << m_primary->radar.getWorldPose().Pos().Distance(m_secondaries[1].radar.getWorldPose().Pos())
          << "  d2=" << m_primary->radar.getWorldPose().Pos().Distance(m_secondaries[2].radar.getWorldPose().Pos())
          << std::endl;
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


        std::unordered_set<gz::sim::Entity> matches = gz::sim::entitiesFromScopedName("iris_with_gimbal::iris_with_standoffs::base_link", ecm);
        if (matches.size() != 1)
        {
            return false;
        }
        m_primary = SimulatedRadar_s<SaSky>{.linkEntity = *matches.begin(), .radar = SaSky()};

        matches = gz::sim::entitiesFromScopedName("landing_pad::secondary_0_link", ecm);
        if (matches.size() != 1)
        {
            return false;
        }
        m_secondaries.push_back(SimulatedRadar_s<SaAnchor>{.linkEntity = *matches.begin(), .radar = SaAnchor(0)});

        matches = gz::sim::entitiesFromScopedName("landing_pad::secondary_1_link", ecm);
        if (matches.size() != 1)
        {
            return false;
        }
        m_secondaries.push_back(SimulatedRadar_s<SaAnchor>{.linkEntity = *matches.begin(), .radar = SaAnchor(1)});

        matches = gz::sim::entitiesFromScopedName("landing_pad::secondary_2_link", ecm);
        if (matches.size() != 1)
        {
            return false;
        }
        m_secondaries.push_back(SimulatedRadar_s<SaAnchor>{.linkEntity = *matches.begin(), .radar = SaAnchor(2)});

        return true;
    }
}


void SaPlugin::updateDevicesState(const gz::sim::EntityComponentManager& ecm)
{
    m_primary->radar.setWorldPose(gz::sim::worldPose(m_primary->linkEntity, ecm));

    for(auto &r : m_secondaries)
    {
        r.radar.setWorldPose(gz::sim::worldPose(r.linkEntity, ecm));
    }
}

} // namespace sa

GZ_ADD_PLUGIN(sa::SaPlugin, gz::sim::System, gz::sim::ISystemPostUpdate)