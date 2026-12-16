#include "SaAnchor.hpp"


namespace sa
{

SaAnchor::SaAnchor(std::unique_ptr<SaLinkModel> linkModel, int id) : SaRadar(std::move(linkModel)), m_id(id) {}

const int SaAnchor::getId(void) const
{
    return m_id;
}

RFCState SaAnchor::getRFCState(const SaRadar& primary)
{
    const SaLinkMeasurement measurement = measureLink(primary, static_cast<std::uint8_t>(m_id));
    return RFCState {.rollRad = 0.0f, .pitchRad = 0.0f,
                     .tx2MinusTx1Db = static_cast<float>(measurement.tx2MinusTx1Db),
                     .tx3MinusTx1Db = static_cast<float>(measurement.tx3MinusTx1Db)};
}


} // namespace sa
