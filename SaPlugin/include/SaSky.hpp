#pragma once

#include <unordered_map>

#include "LinkModel/SaLinkMeasurement.hpp"
#include "SaRadar.hpp"
#include "SaAnchor.hpp"


namespace sa
{

class SaSky : public SaRadar
{
public:
    SaSky(std::unique_ptr<SaLinkModel> linkModel, const std::string& trltConfig);
    int step(std::uint32_t timeMs);
    void procesAnchor(const SaAnchor &anchor);
    SaLinkMeasurement getMeasurement(int id);

private:
    std::unordered_map<uint8_t, SaLinkMeasurement> m_measurements;
};

} // namespace sa
