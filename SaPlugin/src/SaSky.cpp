#include "SaSky.hpp"

#include <stdexcept>

#include "mss_sim.h"

namespace sa
{
SaSky::SaSky(std::unique_ptr<SaLinkModel> linkModel, const std::string& trltConfig, std::uint16_t mavlinkPort) : SaRadar(std::move(linkModel))
{
    MssSim_setMavlinkSource(MSS_SIM_MAVLINK_FIRMWARE);
    int ret = MssSim_init(trltConfig.c_str());
    if (ret != 0)
    {
        throw std::runtime_error("MssSim_init(\"" + trltConfig + "\") failed: " + std::to_string(ret));
    }
    m_outputs.push_back(std::make_unique<SaMavlinkLink>(mavlinkPort));
}

SaSky::SaSky(std::unique_ptr<SaLinkModel> linkModel, const std::string& trltConfig, std::uint16_t mavlinkPort, std::uint16_t webSocketPort) :
    SaSky(std::move(linkModel), trltConfig, mavlinkPort)
{
    m_outputs.push_back(std::make_unique<SaWebSocketServer>(webSocketPort));
}


void SaSky::procesAnchor(SaAnchor& anchor)
{
    RFCState rfcState = anchor.getRFCState(*this);
    MssSim_setRemoteState(anchor.getId(), rfcState.rollRad, rfcState.pitchRad, rfcState.tx2MinusTx1Db, rfcState.tx3MinusTx1Db);
    m_measurements[anchor.getId()] = measureLink(anchor, anchor.getId());
}


int SaSky::step(std::uint32_t timeMs)
{
    MssSim_setTimeMs(timeMs);

    // // Only for MSS_SIM_MAVLINK_LEGACY. With FIRMWARE, mavlink.c takes the attitude from the SITL ATTITUDE messages.
    // const gz::math::Quaterniond q = getWorldPose().Rot();
    // MssSim_setAttitude(static_cast<float>(q.Roll()), static_cast<float>(-q.Pitch()), static_cast<float>(yawNedRad()));

    std::vector<MssSimMeasurement_s> buff;
    for (std::pair<const std::uint8_t, SaLinkMeasurement>& entry : m_measurements)
    {
        const SaLinkMeasurement& meas = entry.second;
        buff.push_back(
            MssSimMeasurement_s {
                .id           = meas.remoteId,
                .detected     = static_cast<std::uint8_t>(meas.detected),
                .rangeM       = static_cast<float>(meas.rangeM),
                .snrDb        = static_cast<float>(meas.snrDb),
                .azimuthRad   = static_cast<float>(GZ_DTOR(meas.azimuthDeg)),
                .elevationRad = static_cast<float>(GZ_DTOR(meas.elevationDeg))});
    }
    m_measurements.clear();
    int ret = MssSim_processMeasurements(buff.data(), buff.size());
    // Called also with no bytes: the sinks use it for connection housekeeping.
    const std::vector<std::uint8_t> bytes = takeMavlinkTx();
    for (std::size_t link = 0; link < m_outputs.size(); ++link)
    {
        m_outputs[link]->send(bytes);
        // Each output is a separate byte stream: its index is the firmware Rx link.
        const std::vector<std::uint8_t> received = m_outputs[link]->takeReceived();
        if (!received.empty())
        {
            MssSim_mavlinkRx(static_cast<std::uint8_t>(link), received.data(), static_cast<std::uint32_t>(received.size()));
        }
    }

    return ret;
}

SaLinkMeasurement SaSky::getMeasurement(int id)
{
    return m_measurements.at(id);
}

std::vector<std::uint8_t> SaSky::takeMavlinkTx()
{
    std::vector<std::uint8_t> bytes(MSS_SIM_MAVLINK_TX_MAX);
    const std::uint32_t used = MssSim_mavlinkTx(bytes.data(), static_cast<std::uint32_t>(bytes.size()));
    bytes.resize(used);
    return bytes;
}

double SaSky::yawNedRad() const
{
    // Gazebo yaw: ENU, 0 = east, counter-clockwise. NED yaw: 0 = north, clockwise. Wrapped to [-pi, pi].
    return std::remainder(GZ_PI / 2.0 - getWorldPose().Rot().Yaw(), 2.0 * GZ_PI);
}

} // namespace sa
