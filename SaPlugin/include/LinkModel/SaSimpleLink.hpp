#pragma once

#include <random>

#include "LinkModel/SaLinkModel.hpp"


class SaSimpleLink : public SaLinkModel
{
public:
    SaSimpleLink(float stdDevPerc, double snrAt1mDb, std::uint32_t seed);

    SaLinkMeasurement measure(const gz::math::Pose3d& localPose, const gz::math::Pose3d& remotePose, std::uint8_t remoteId) override;

protected:
private:
    double m_snrAt1mDb;
    std::mt19937 m_rng;
    std::normal_distribution<double> m_rangeNoise;
    double m_stdDevPerc;
};