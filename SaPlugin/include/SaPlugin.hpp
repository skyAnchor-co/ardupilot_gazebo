#pragma once

#include <chrono>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <iostream>
#include <optional>
#include <vector>

#include "SaRadar.hpp"
#include "SaSky.hpp"
#include "SaAnchor.hpp"

namespace sa
{
class SaPlugin : public gz::sim::System, public gz::sim::ISystemPostUpdate
{
public:
    SaPlugin();

    void PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager& ecm) override;

private:
    bool initDevices(const gz::sim::EntityComponentManager& ecm);
    void updateDevicesState(const gz::sim::EntityComponentManager& ecm);



    template<typename T>
    struct SimulatedRadar_s
    {
        gz::sim::Entity linkEntity;
        T radar;
    };

    std::chrono::milliseconds m_lastSample {0};
    std::vector<SimulatedRadar_s<SaAnchor>> m_secondaries;
    std::optional<SimulatedRadar_s<SaSky>> m_primary;
};
} // namespace sa