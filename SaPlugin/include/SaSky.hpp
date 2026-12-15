#pragma once

#include <unordered_map>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "LinkModel/SaLinkMeasurement.hpp"
#include "SaRadar.hpp"
#include "SaAnchor.hpp"
#include "LinkModel/SaMavlinkLink.hpp"

#include "diagnostics/diagnostics.h"


namespace sa
{

class SaSky : public SaRadar
{
public:
    SaSky(std::unique_ptr<SaLinkModel> linkModel, const std::string& trltConfig, std::uint16_t mavlinkPort = 5762);
    int step(std::uint32_t timeMs);
    void procesAnchor(const SaAnchor &anchor);
    SaLinkMeasurement getMeasurement(int id);
    bool getDiagnostics(DiagnosticsData_u& out) const;


private:
    std::unordered_map<uint8_t, SaLinkMeasurement> m_measurements;
    std::vector<std::uint8_t> takeMavlinkTx();
    std::unique_ptr<SaMavlinkLink> m_mavlinkLink;
};

} // namespace sa
