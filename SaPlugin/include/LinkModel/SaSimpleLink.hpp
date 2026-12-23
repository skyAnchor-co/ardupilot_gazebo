#pragma once

#include <cstdint>
#include <random>
#include <unordered_map>

#include "LinkModel/SaLinkModel.hpp"


// Defaults fitted to real data: AMS regression rig (2026-12-11) and flight logs 96/97 (2026-07-30).
struct SaSimpleLinkParams
{
    double rangeSigmaM          = 0.015;  // constant, not proportional to range
    double snrAt1mDb            = 60.4;   // on both antenna axes
    double snrDbPerDecade       = 20.0;   // free space, one-way link
    double antennaLossDbPerDeg2 = 0.0021; // per antenna: loss = k * angle^2 (3 dB at 38 deg)
    double snrSigmaDb           = 1.8;
    double polarisationSigmaDb  = 0.8;    // on each of tx2-tx1, tx3-tx1
    double dropoutStartProb     = 0.000;  // per step, while locked
    double dropoutEndProb       = 0.2;    // per step, while lost (mean burst 5 steps)
    double snrLockThresholdDb   = 22.0;   // model limit, not a firmware value: about where the lock got unreliable in flight logs 96/97
    double azimuthSigmaDeg      = 0.45;
    double elevationSigmaDeg    = 0.17;
};

class SaSimpleLink : public SaLinkModel
{
public:
    SaSimpleLink(const SaSimpleLinkParams& params, std::uint32_t seed);

    SaLinkMeasurement measure(const gz::math::Pose3d& localPose, const gz::math::Pose3d& remotePose, std::uint8_t remoteId) override;

protected:
private:
    SaSimpleLinkParams m_params;
    std::mt19937 m_rng;
    std::normal_distribution<double> m_gauss;         // N(0, 1), scaled per use
    std::uniform_real_distribution<double> m_uniform; // U(0, 1)
    std::unordered_map<std::uint8_t, bool> m_lost;    // dropout state per remote: one model measures several links
};
