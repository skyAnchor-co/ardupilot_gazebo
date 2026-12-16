#pragma once

#include "SaRadar.hpp"


namespace sa
{

struct RFCState
{
    float rollRad;
    float pitchRad;
    float tx2MinusTx1Db;
    float tx3MinusTx1Db;
};

class SaAnchor : public SaRadar
{
public:
    SaAnchor(std::unique_ptr<SaLinkModel> linkModel, int id);
    const int getId(void) const;
    RFCState getRFCState(const SaRadar& primary);

private:
    int m_id;
};

} // namespace sa
