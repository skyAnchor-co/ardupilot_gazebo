#include "SaSky.hpp"

#include <stdexcept>

#include "mss_sim.h"

namespace sa
{
SaSky::SaSky(std::unique_ptr<SaLinkModel> linkModel, const std::string& trltConfig, std::uint16_t mavlinkPort) : SaRadar(std::move(linkModel))
{
    int ret = MssSim_init(trltConfig.c_str());
    if (ret != 0)
    {
        throw std::runtime_error("MssSim_init(\"" + trltConfig + "\") failed: " + std::to_string(ret));
    }
    m_mavlinkLink = std::make_unique<SaMavlinkLink>(mavlinkPort);
}


void SaSky::procesAnchor(const SaAnchor& anchor)
{
    RFCState rfcState = anchor.getRFCState();
    MssSim_setRemoteState(anchor.getId(), rfcState.rollRad, rfcState.pitchRad, rfcState.tx2MinusTx1Db, rfcState.tx3MinusTx1Db);
    m_measurements[anchor.getId()] = measureLink(anchor, anchor.getId());
}


int SaSky::step(std::uint32_t timeMs)
{
    MssSim_setTimeMs(timeMs);
    const gz::math::Quaterniond q = getWorldPose().Rot();
    MssSim_setAttitude(static_cast<float>(q.Roll()), static_cast<float>(-q.Pitch()), static_cast<float>(GZ_PI / 2.0 - q.Yaw()));

    std::vector<MssSimMeasurement_s> buff;
    for (std::pair<const std::uint8_t, SaLinkMeasurement>& entry : m_measurements)
    {
        const SaLinkMeasurement& meas = entry.second;
        buff.push_back(
            MssSimMeasurement_s {
                .id       = meas.remoteId,
                .detected = static_cast<std::uint8_t>(meas.detected),
                .rangeM   = static_cast<float>(meas.rangeM),
                .snrDb    = static_cast<float>(meas.snrDb)});
    }
    m_measurements.clear();
    int ret = MssSim_processMeasurements(buff.data(), buff.size());
    m_mavlinkLink->send(takeMavlinkTx());

    return ret;
}

SaLinkMeasurement SaSky::getMeasurement(int id)
{
    return m_measurements.at(id);
}

bool SaSky::getDiagnostics(DiagnosticsData_u& out) const
{
    return MssSim_getDiagnostics(&out) == 1;
}

std::vector<std::uint8_t> SaSky::takeMavlinkTx()
{
    std::vector<std::uint8_t> bytes(MSS_SIM_MAVLINK_TX_MAX);
    const std::uint32_t used = MssSim_mavlinkTx(bytes.data(), static_cast<std::uint32_t>(bytes.size()));
    bytes.resize(used);
    return bytes;
}


} // namespace sa
