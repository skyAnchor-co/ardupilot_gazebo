#include "SaSky.hpp"

#include <stdexcept>

#include "mss_sim.h"

namespace sa
{
SaSky::SaSky(std::unique_ptr<SaLinkModel> linkModel, const std::string& trltConfig) : SaRadar(std::move(linkModel))
{
    int ret = MssSim_init(trltConfig.c_str());
    if (ret != 0)
    {
        throw std::runtime_error("MssSim_init(\"" + trltConfig + "\") failed: " + std::to_string(ret));
    }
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
    MssSim_setAttitude(0.0f, 0.0f, 0.0f);

    std::vector<MssSimMeasurement_s> buff;
    for (std::pair<const std::uint8_t, SaLinkMeasurement>& entry : m_measurements)
    {
        const SaLinkMeasurement& meas = entry.second;
        buff.push_back(MssSimMeasurement_s 
            {.id = meas.remoteId,
             .detected = static_cast<std::uint8_t>(meas.detected),
             .rangeM = static_cast<float>(meas.rangeM),
             .snrDb = static_cast<float>(meas.snrDb)});
    }
    m_measurements.clear();
    return MssSim_processMeasurements(buff.data(), buff.size());
}

SaLinkMeasurement SaSky::getMeasurement(int id)
{
    return m_measurements.at(id);
}

} // namespace sa
