#ifndef MSS_SIM_H_
#define MSS_SIM_H_

/* Simulation-only API used by the host (Gazebo plugin) to drive the MSS core. */

#include <stdint.h>
#include "diagnostics/diagnostics.h"   /* DiagnosticsData_u */

#ifdef __cplusplus
extern "C" {
#endif




/* Who builds the MAVLink frames returned by MssSim_mavlinkTx(). */
typedef enum
{
    /* Sim copy of the firmware output: HEARTBEAT, LANDING_TARGET, DEBUG_FLOAT_ARRAY. */
    MSS_SIM_MAVLINK_LEGACY = 0,
    /* The firmware MAVLink application (mavlink.c), as on the TI target. */
    MSS_SIM_MAVLINK_FIRMWARE = 1,
} MssSimMavlinkSource_e;

/* Selects the MAVLink source; default MSS_SIM_MAVLINK_LEGACY.
 * Call before MssSim_init(), which starts the firmware MAVLink application when needed. */
void MssSim_setMavlinkSource(MssSimMavlinkSource_e source);

/* Sets the time returned by MssPort_getTimeMs(). Called every simulation step. */
void MssSim_setTimeMs(uint32_t timeMs);

/* Configures the MSS core with the firmware defaults and registers one TRLT
 * binding for the MAVLink precision-landing application.
 * trltConfig: anchor positions "id,x,y,z*id,x,y,z*...", e.g. "0,1,-1,0*1,0,1,0*2,-1,-1,0".
 * Returns 0 on success. Call once before any other MSS processing. */
int32_t MssSim_init(const char* trltConfig);

/* Feeds one DSS output report batch into the MSS core, the same data the DSS sends
 * over the mailbox (MMWDEMO_DSS2MSS_OUTPUT_REPORT_BATCH): MAX_IDS packed outputReport_t.
 * Runs the location engine once all IDs of the batch are in.
 * Returns 1 when a new position was computed, 0 when not, -1 on a size mismatch. */
int32_t MssSim_processReports(const void* reports, uint32_t size);

/* One primary-to-anchor link measurement from the simulator for one step. */
typedef struct
{
    uint8_t id;        /* anchor (secondary) ID, 0..3 */
    uint8_t detected;  /* 0 when the primary has no lock on this anchor in this step */
    float   rangeM;    /* measured range [m] */
    float   snrDb;     /* measured SNR [dB] */
    /* Direction to the anchor in the primary antenna frame (x right, y forward,
     * z from the antenna towards the pad), as math3d.c native_to_cart() expects:
     * azimuthRad = asin(x / r), elevationRad = asin(y / r). */
    float   azimuthRad;
    float   elevationRad;
} MssSimMeasurement_s;

/* Encodes measurements into a DSS output report batch with the radar parameters
 * set by MssSim_init() and feeds it to MssSim_processReports().
 * IDs not listed, not detected or out of the radar range are sent as reports without lock.
 * Returns the MssSim_processReports() result, or -1 on NULL, count > 4 or an ID > 3. */
int32_t MssSim_processMeasurements(const MssSimMeasurement_s* measurements, uint32_t count);

/* Drone attitude as sent by the flight controller in MAVLink ATTITUDE [rad].
 * Call every simulation step (at least every 300 ms); the first call after
 * MssSim_init() always reports a timeout, valid from the second call.
 * With MSS_SIM_MAVLINK_FIRMWARE mavlink.c also sets the attitude from the ATTITUDE messages
 * received through MssSim_mavlinkRx(), as on TI; then call this only when the attitude
 * should not come from the flight controller (e.g. no SITL connected). */
void MssSim_setAttitude(float rollRad, float pitchRad, float yawRad);

/* State of one anchor (secondary) as received over RFC SENSE_STREAM.
 * tx2MinusTx1Db / tx3MinusTx1Db: polarisation SNR differences measured by the anchor [dB].
 * Call every simulation step for each anchor; valid from the second call, like above. */
void MssSim_setRemoteState(uint8_t id, float rollRad, float pitchRad,
                           float tx2MinusTx1Db, float tx3MinusTx1Db);

/* Copies the location engine diagnostics of binding 0 into *out (caller-owned).
 * This is the exact payload mavlink.c sends as DEBUG_FLOAT_ARRAY (out->floatArrayData);
 * fields can be read by name through out->structData.
 * Returns 1 when filled, 0 before the first processed batch (out zeroed), -1 when out is NULL. */
int32_t MssSim_getDiagnostics(DiagnosticsData_u* out);

/* Buffer size that always fits all packets of one MssSim_mavlinkTx() call. */
#define MSS_SIM_MAVLINK_TX_MAX 1024U

/* MAVLink link to the flight controller as a byte stream (the UART on TI).
 *
 * MssSim_mavlinkTx() writes into buf. With MSS_SIM_MAVLINK_LEGACY:
 *  - HEARTBEAT every ~333 ms of sim time (MssSim_setTimeMs()), like the TI firmware,
 *  and for the last processed batch:
 *  - LANDING_TARGET in MAV_FRAME_BODY_FRD, only when the location state is OK,
 *  - DEBUG_FLOAT_ARRAY with the diagnostics (the MssSim_getDiagnostics() payload).
 * Packets that do not fit in maxLen are dropped (use MSS_SIM_MAVLINK_TX_MAX).
 * With MSS_SIM_MAVLINK_FIRMWARE: everything mavlink.c sent since the last call, as
 * configured in the sim app config. Bytes that do not fit in maxLen are kept for the
 * next call, so frames may be split between calls (it is a byte stream).
 * Call it once after each MssSim_processMeasurements(). Returns the number of bytes
 * written; 0 when there is nothing to send.
 *
 * MssSim_mavlinkRx() takes bytes received on one link (the UART input on TI), e.g. from
 * SITL or ARC Web. link is the index of the byte stream, 0 .. MSS_SIM_MAVLINK_RX_LINKS-1;
 * each link has its own frame parser, so frames split between calls never mix with
 * another link. With MSS_SIM_MAVLINK_FIRMWARE the whole frames go to the mavlink.c
 * receiver, and its replies come out of the next MssSim_mavlinkTx(). With
 * MSS_SIM_MAVLINK_LEGACY they are ignored; attitude comes from MssSim_setAttitude(). */
#define MSS_SIM_MAVLINK_RX_LINKS 4U
uint32_t MssSim_mavlinkTx(uint8_t* buf, uint32_t maxLen);
void MssSim_mavlinkRx(uint8_t link, const uint8_t* buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* MSS_SIM_H_ */
