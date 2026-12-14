#pragma once

#include <chrono>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "SaAnchor.hpp"
#include "SaRadar.hpp"
#include "SaSky.hpp"

namespace sa
{
class SaPlugin : public gz::sim::System, public gz::sim::ISystemPostUpdate
{
public:
    SaPlugin();

    void PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager& ecm) override;

private:
    bool initDevices(const gz::sim::EntityComponentManager& ecm);
    void updateAnchorPoses(const gz::sim::EntityComponentManager& ecm);
    void updateSkyPoses(const gz::sim::EntityComponentManager& ecm);

    std::string secPos2Config(void);


    template <typename T>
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