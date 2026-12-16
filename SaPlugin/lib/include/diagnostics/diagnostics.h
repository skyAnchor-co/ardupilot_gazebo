/*
 * diagnostics.h
 *
 */

#ifndef DIAGNOSTICS_H_
#define DIAGNOSTICS_H_

#include <stdint.h>
#if defined(DIAGNOSTICS_DESCRIPTOR_GENERATION)
/* Host-side layout generation needs only the track count, not the TI SDK. */
#ifndef MAX_TRACKS
#error "Pass -DMAX_TRACKS=<firmware track count> when generating diagnostics descriptors"
#endif
#else
#include "../common/mmw_config.h"
#endif

#define DIAGNOSTICS_REMOTE_COUNT 3U

typedef uint8_t enc_angle;

typedef struct DiagnosticsCartesian_s
{
    float x;
    float y;
    float z;
} DiagnosticsCartesian_t;

typedef struct DiagnosticsRotation_s
{
    float roll;
    float pitch;
    float yaw;
} DiagnosticsRotation_t;

typedef struct DiagnosticsCartesianCm_s
{
    int16_t x;
    int16_t y;
    int16_t z;
} DiagnosticsCartesianCm_t;

typedef struct DiagnosticsKalmanDemirroring_s
{
    DiagnosticsCartesianCm_t unmirroredSolution;
    DiagnosticsCartesianCm_t mirroredSolution;
    DiagnosticsCartesianCm_t outputUnMirrored;
    DiagnosticsCartesianCm_t outputMirrored;
    uint16_t filtered_innovation_mm;
    uint16_t filtered_innovation_mir_mm;
    int16_t  residual_diff_integral_zdeflect_weighted_x5;
} DiagnosticsKalmanDemirroring_t;

typedef struct DiagnosticsDataRemote_s_t
{
    // ID + Lock Quality
    uint8_t   id;
    int8_t    lock_count;
    uint8_t   snr_db;
    uint8_t   range_samples_used;

    // Native Measurements
    float     range_sd;
    float     range_cm;
    int16_t   enc_tx2_minus_tx1;
    int16_t   enc_tx3_minus_tx1;
    int16_t   azimuth_cdeg;
    int16_t   elevation_cdeg;
    enc_angle raw_angle;

    // Remote states
    uint8_t   gravi_state;
    uint8_t   pol_state;
    int8_t    track_sel;
    int8_t    track_recv;
    int8_t    track_peak;
    uint8_t   peak_frame;

    // Communication Stats
    uint8_t   comms_db;
    uint8_t   commsError;
    uint8_t   clippedNatToCart;
    uint8_t   peak_snr;
    uint8_t   position_tx_not_started;
    // uint8_t   sDroppedD2M;

    // Deflection Measurements
    enc_angle zdeflect;
    uint8_t   too_deflected;
    uint8_t   deflection_blend;

    uint8_t local_dominant_track;
    uint8_t candidate_track;
    uint8_t candidate_state;
    uint8_t candidate_half;
    uint8_t last_switch_sync_id;
    uint8_t switch_count;
    uint8_t prev_dominant_track;
    uint8_t candidate_duration;
    uint8_t per_window_valid_selected[MAX_TRACKS];

} DiagnosticsDataRemote_s;

typedef struct DiagnosticsData_s_t {
    DiagnosticsDataRemote_s remote[DIAGNOSTICS_REMOTE_COUNT];

    // Demirroring / Polarisation
    int16_t   combined_zangvel;
    int8_t    polrsn_de_mirror;
    uint8_t   antenna_to_use;
    float     fused_angle;

    // Remote Pose
    int16_t   orientation_yaw_cdeg;
    enc_angle orientation_roll;
    enc_angle orientation_pitch;
    float     rem_x;
    float     rem_y;
    float     rem_z;

    // MAVLink Packet Stats
    int8_t   rxPacketAttTotal;
    int8_t   rxPacketLocalPosTotal;
    int8_t   rxPacketRecvTotal;
    int8_t   rxPacketDropped;
    uint8_t   rxUARTDropStatus;

    uint8_t   binding_strategy;

    // Location Engine States
    uint8_t   location_state;
    uint8_t   local_gravi_state;
    uint8_t   local_fusion_state;
    uint8_t   sec_sel_state;

    // Secondary Information
    uint8_t   missing_count_bitmap;
    uint8_t   secIdBitmask;
    uint8_t   sec_sel_remote_idx;
    uint8_t   sec_sel_id;

    // Single Secondary Switch
    uint8_t   single_sec_coord_zero_zero_idx;
    uint8_t   tril_too_deflected;
    uint8_t   tril_deflection_blend;
    uint8_t   polarisation_gated;

    // uint8_t   padding[1];
    DiagnosticsKalmanDemirroring_t kalmanDemirroring;
} DiagnosticsData_s;



typedef struct SecondaryDiagnosticsData_s_t {
    // Fedback remote reference frame, and full pose states.
    DiagnosticsCartesian_t  rem_ref;
    DiagnosticsRotation_t   orientation; //Yaw set to 0.0
    DiagnosticsCartesian_t  acceleration;
    DiagnosticsRotation_t   angular_velocity;

    uint16_t                rfc_parse_error;
    uint16_t                state_on_error;
    uint16_t                comms_err_cnt;
    float                   ctrl_sense_rx_hz;
    float                   ctrl_sense_desired_period; // milliseconds
    uint8_t                 polarisation_state;
    uint8_t                 gravimeter_state;
    uint8_t                 imu_state;
    uint8_t                 antenna_to_use;
    uint8_t                 det_set;
    uint8_t                 scan_state; // May report diagnostic-only SCAN_STATE_LOCK_SUSPECT.
    uint8_t                 secondary_id;

    // PID lock quality over the last ~100 ms window, lock states only.
    float                   lock_snr_db;
    float                   lock_comms_snr_db;
    float                   lock_pid_err_rms_bins;
    float                   lock_pid_err_max_bins;
    uint16_t                lock_hits;
    uint16_t                lock_misses;

    // Dominant track requested by primary, and the track being cycled by search.
    uint8_t                 dominant_track;
    uint8_t                 search_track;
    uint8_t                 tx_track;

    // Primary/secondary clock drift estimate, normalised to secondary frame units.
    float                   norm_drift;

    uint8_t                 rem_ref_status; // Status of the recieved remote reference frame
    uint8_t                 rem_ref_primary_location_state; // State of the primary location engine
    uint8_t                 rem_ref_mode; // Mode that remote reference frame was calucalted from (e.g. DRCT, TRLT)
    uint8_t                 rem_ref_missing_bitmap; // primary location engine missing bitmap
} SecondaryDiagnosticsData_s;





uint8_t enc_angle_as_uint8(float ang_deg);
// Round and saturate; NaN encodes as INT16_MIN / UINT16_MAX.
int16_t enc_scaled_as_int16(float value, float scale);
uint16_t enc_scaled_as_uint16(float value, float scale);
void enc_cartesian_as_cm(DiagnosticsCartesianCm_t* out, float x_m, float y_m, float z_m);

#define DIAGNOSTIC_FLOAT_ARRAY_SIZE 58

typedef float DiagnosticsFloatArray_a[DIAGNOSTIC_FLOAT_ARRAY_SIZE];

typedef union DiagnosticsData_u_t {
    DiagnosticsFloatArray_a floatArrayData;
    DiagnosticsData_s structData;
} DiagnosticsData_u;

typedef union SecondaryDiagnosticsData_u_t {
    DiagnosticsFloatArray_a floatArrayData;
    SecondaryDiagnosticsData_s structData;
} SecondaryDiagnosticsData_u;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(DiagnosticsData_s) <= sizeof(DiagnosticsFloatArray_a),
    "DiagnosticsData_s is larger than DiagnosticsData_u union. Aborting build.");
_Static_assert(sizeof(SecondaryDiagnosticsData_s) <= sizeof(DiagnosticsFloatArray_a),
    "SecondaryDiagnosticsData_s is larger than SecondaryDiagnosticsData_u union. Aborting build.");
#else
typedef char DiagnosticsData_s_size_must_fit_union[
    (sizeof(DiagnosticsData_s) <= sizeof(DiagnosticsFloatArray_a)) ? 1 : -1];
#endif


#endif  // DIAGNOSTICS_H_
