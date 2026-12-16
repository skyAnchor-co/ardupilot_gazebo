#include "LinkModel/SaLinkModel.hpp"



double SaLinkModel::linearAntennaGainDb(double angleRad)
{
    const double amplitude = std::max(std::abs(std::cos(angleRad)), 0.0316);
    return 20.0 * std::log10(amplitude);
}