#include "LinkModel/SaSimpleLink.hpp"

#include <cmath>


SaSimpleLink::SaSimpleLink(float stdDevPerc, double snrAt1mDb, std::uint32_t seed) :
    m_snrAt1mDb(snrAt1mDb),
    m_rng(seed),
    m_rangeNoise(0.0, 1.0),
    m_stdDevPerc(stdDevPerc)
{}


SaLinkMeasurement SaSimpleLink::measure(const gz::math::Pose3d& localPose, const gz::math::Pose3d& remotePose, std::uint8_t remoteId)
{
    SaLinkMeasurement measurement = {};
    double trueRange = localPose.Pos().Distance(remotePose.Pos());
    
    measurement.rangeM = trueRange + m_rangeNoise(m_rng)*trueRange*m_stdDevPerc/100.0;
    measurement.azimuthDeg = 0.0;
    measurement.elevationDeg = 0.0; 
    measurement.detected = true;
    measurement.remoteId = remoteId;
    measurement.snrDb = m_snrAt1mDb - 20.0 * std::log10(trueRange);;

    return measurement;
}