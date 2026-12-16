#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "LinkModel/SaLinkMeasurement.hpp"
#include "SaAnchor.hpp"
#include "SaRadar.hpp"
#include "comm/SaByteSink.hpp"
#include "comm/SaMavlinkLink.hpp"
#include "comm/SaWebSocketServer.hpp"
#include "diagnostics/diagnostics.h"


namespace sa
{

class SaSky : public SaRadar
{
public:
    // MAVLink goes to SITL over TCP (mavlinkPort).
    SaSky(std::unique_ptr<SaLinkModel> linkModel, const std::string& trltConfig, std::uint16_t mavlinkPort = 5762);
    // As above, plus the same MAVLink stream on a WebSocket server (webSocketPort), e.g. for ARC Web.
    SaSky(std::unique_ptr<SaLinkModel> linkModel, const std::string& trltConfig, std::uint16_t mavlinkPort, std::uint16_t webSocketPort);
    int step(std::uint32_t timeMs);
    void procesAnchor(SaAnchor& anchor);
    SaLinkMeasurement getMeasurement(int id);
    bool getDiagnostics(DiagnosticsData_u& out) const;


private:
    std::unordered_map<uint8_t, SaLinkMeasurement> m_measurements;
    std::vector<std::uint8_t> takeMavlinkTx();
    std::vector<std::unique_ptr<SaByteSink>> m_outputs; // every step's MAVLink bytes go to all of them
    double yawNedRad() const;
};

} // namespace sa
