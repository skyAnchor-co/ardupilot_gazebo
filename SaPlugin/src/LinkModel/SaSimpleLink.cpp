#include "LinkModel/SaSimpleLink.hpp"

#include <cmath>
#include <algorithm>

SaSimpleLink::SaSimpleLink(const SaSimpleLinkParams& params, std::uint32_t seed) : m_params(params), m_rng(seed), m_gauss(0.0, 1.0), m_uniform(0.0, 1.0) {}


SaLinkMeasurement SaSimpleLink::measure(const gz::math::Pose3d& localPose, const gz::math::Pose3d& remotePose, std::uint8_t remoteId)
{
    SaLinkMeasurement measurement = {};
    double trueRange              = localPose.Pos().Distance(remotePose.Pos());

    // Lock dropouts come in bursts (flight logs): two-state Markov chain, at most one switch per step.
    bool& lost              = m_lost[remoteId];
    const double switchProb = lost ? m_params.dropoutEndProb : m_params.dropoutStartProb;
    if (m_uniform(m_rng) < switchProb)
    {
        lost = !lost;
    }

    // Range clamped at 0.1 m: log10 must not see 0 if the radars ever touch.
    measurement.snrDb        = m_params.snrAt1mDb - m_params.snrDbPerDecade * std::log10(std::max(trueRange, 0.1)) + m_params.snrSigmaDb * m_gauss(m_rng);
    measurement.remoteId     = remoteId;
    measurement.detected     = !lost && (measurement.snrDb >= m_params.snrLockThresholdDb);
    measurement.rangeM       = trueRange + m_params.rangeSigmaM * m_gauss(m_rng);
    measurement.azimuthDeg   = 0.0;
    measurement.elevationDeg = 0.0;

    // Local = anchor, remote = primary. Anchor antenna tx2 (0 deg) points along config +y (north)
    // when the anchor yaw in Gazebo is 0, so for such an anchor theta equals the drone NED yaw.
    const double thetaRad = GZ_PI / 2.0 + localPose.Rot().Yaw() - remotePose.Rot().Yaw();
    // Anchor antennas tx1, tx2, tx3 at -60, 0, +60 deg; matches the lookup tables in polarisation.c.
    const double antennaSpacingRad = GZ_PI / 3.0;
    const double tx1Db             = linearAntennaGainDb(thetaRad + antennaSpacingRad);
    const double tx2Db             = linearAntennaGainDb(thetaRad);
    const double tx3Db             = linearAntennaGainDb(thetaRad - antennaSpacingRad);
    measurement.tx2MinusTx1Db      = tx2Db - tx1Db + m_params.polarisationSigmaDb * m_gauss(m_rng);
    measurement.tx3MinusTx1Db      = tx3Db - tx1Db + m_params.polarisationSigmaDb * m_gauss(m_rng);

    return measurement;
}