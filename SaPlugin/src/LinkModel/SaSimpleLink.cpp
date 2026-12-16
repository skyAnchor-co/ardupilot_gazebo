#include "LinkModel/SaSimpleLink.hpp"

#include <cmath>


SaSimpleLink::SaSimpleLink(float stdDevPerc, double snrAt1mDb, std::uint32_t seed) :
    m_snrAt1mDb(snrAt1mDb), m_rng(seed), m_rangeNoise(0.0, 1.0), m_stdDevPerc(stdDevPerc)
{
}


SaLinkMeasurement SaSimpleLink::measure(const gz::math::Pose3d& localPose, const gz::math::Pose3d& remotePose, std::uint8_t remoteId)
{
    SaLinkMeasurement measurement = {};
    double trueRange              = localPose.Pos().Distance(remotePose.Pos());

    measurement.rangeM       = trueRange + m_rangeNoise(m_rng) * trueRange * m_stdDevPerc / 100.0;
    measurement.azimuthDeg   = 0.0;
    measurement.elevationDeg = 0.0;
    measurement.detected     = true;
    measurement.remoteId     = remoteId;
    measurement.snrDb        = m_snrAt1mDb - 20.0 * std::log10(trueRange);

    // Local = anchor, remote = primary. Anchor antenna tx2 (0 deg) points along config +y (north)
    // when the anchor yaw in Gazebo is 0, so for such an anchor theta equals the drone NED yaw.
    const double thetaRad = GZ_PI / 2.0 + localPose.Rot().Yaw() - remotePose.Rot().Yaw();
    // Anchor antennas tx1, tx2, tx3 at -60, 0, +60 deg; matches the lookup tables in polarisation.c.
    const double antennaSpacingRad = GZ_PI / 3.0;
    const double tx1Db             = linearAntennaGainDb(thetaRad + antennaSpacingRad);
    const double tx2Db             = linearAntennaGainDb(thetaRad);
    const double tx3Db             = linearAntennaGainDb(thetaRad - antennaSpacingRad);
    measurement.tx2MinusTx1Db      = tx2Db - tx1Db;
    measurement.tx3MinusTx1Db      = tx3Db - tx1Db;

    return measurement;
}