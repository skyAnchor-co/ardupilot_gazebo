#include "SaAnchor.hpp"

namespace sa
{

SaAnchor::SaAnchor(std::unique_ptr<SaLinkModel> linkModel, int id) : SaRadar(std::move(linkModel)), m_id(id) {}

const int SaAnchor::getId(void) const
{
    return m_id;
}

RFCState SaAnchor::getRFCState(void) const
{
    return RFCState {.rollRad = 0.0f, .pitchRad = 0.0f, .tx2MinusTx1Db = 10.0f, .tx3MinusTx1Db = 0.0f};
}


} // namespace sa
