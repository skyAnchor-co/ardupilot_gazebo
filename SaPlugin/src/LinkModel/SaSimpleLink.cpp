#include "LinkModel/SaSimpleLink.hpp"

#include <algorithm>
#include <cmath>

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

    // Direction to the remote radar in the local body frame (Gazebo FLU: x forward, y left, z up).
    const gz::math::Vector3d toRemote = localPose.Rot().RotateVectorReverse(remotePose.Pos() - localPose.Pos());
    const double safeRange            = std::max(trueRange, 0.1);

    // Off-axis angles: the drone angle includes its tilt, the anchor is assumed level.
    const double heightM        = std::abs(localPose.Pos().Z() - remotePose.Pos().Z());
    const double droneAngleDeg  = GZ_RTOD(std::acos(std::clamp(std::abs(toRemote.Z()) / safeRange, 0.0, 1.0)));
    const double anchorAngleDeg = GZ_RTOD(std::acos(std::clamp(heightM / safeRange, 0.0, 1.0)));
    const double antennaLossDb  = m_params.antennaLossDbPerDeg2 * (droneAngleDeg * droneAngleDeg + anchorAngleDeg * anchorAngleDeg);

    // Range clamped at 0.1 m: log10 must not see 0 if the radars ever touch.
    measurement.snrDb    = m_params.snrAt1mDb - m_params.snrDbPerDecade * std::log10(std::max(trueRange, 0.1)) - antennaLossDb + m_params.snrSigmaDb * m_gauss(m_rng);
    measurement.remoteId = remoteId;
    measurement.detected = !lost && (measurement.snrDb >= m_params.snrLockThresholdDb);
    measurement.rangeM   = trueRange + m_params.rangeSigmaM * m_gauss(m_rng);

    // Primary antenna frame as in the firmware native_to_cart(): x right, y forward, z towards the pad.
    const double rightM      = -toRemote.Y();
    const double forwardM    = toRemote.X();

    measurement.azimuthDeg   = GZ_RTOD(std::asin(std::clamp(rightM / safeRange, -1.0, 1.0))) + m_params.azimuthSigmaDeg * m_gauss(m_rng);
    measurement.elevationDeg = GZ_RTOD(std::asin(std::clamp(forwardM / safeRange, -1.0, 1.0))) + m_params.elevationSigmaDeg * m_gauss(m_rng);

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