#ifndef STAGE_FLOW_CAL_H
#define STAGE_FLOW_CAL_H

#include <stdint.h>
#include <stdbool.h>

/* Rotation calibration: gyro ring (about 512 ms at 250 Hz, leaving >120 ms
 * margin beyond the maximum 8-frame 300 ms flow window plus 80 ms exposure
 * delay) and the exposure delays tried, 0..80 ms in 8 ms steps. Fallback
 * defaults match stage_params.h parameters 131..141 when fields are left zero. */
#define CAL_ROT_RING 128u
#define CAL_ROT_DELAYS 11u
#define CAL_ROT_DELAY_STEP 8u
#define CAL_ROT_WINDOW_FRAMES 3u
#define CAL_ROT_RATE_MIN .25f   /* rad/s (~14.3 deg/s): parameter 131 */
#define CAL_ROT_YAW_MAX .45f    /* rad/s (~25.8 deg/s): parameter 132 */
#define CAL_ROT_CLIMB_MAX .35f  /* m/s: parameter 133 */
#define CAL_ROT_TILT_MAX .7f    /* rad (~40.1 deg): parameter 140 */
#define CAL_ROT_SPIN_MAX 4.f    /* rad/s (~229.2 deg/s): parameter 141 */
#define CAL_ROT_RANGE_MAX 3.f   /* m: parameter 110 (FLOW_MAX_HEIGHT) */
#define CAL_ROT_TIMEOUT_MS 600000u /* ms (10 min): parameter 138 */

enum cal_state { CAL_IDLE, CAL_RUNNING, CAL_READY, CAL_INVALID };
enum cal_reason {
    CAL_OK, CAL_PROTOCOL, CAL_IMU, CAL_TILT, CAL_ROTATION, CAL_RANGE,
    CAL_FLOW, CAL_GAP, CAL_TOO_SHORT, CAL_OVERFLOW, CAL_TIMEOUT, CAL_POWER,
    CAL_GROUND /* air calibration: not hovering in step 5 (windows wait) */
};
struct stage_cal_sample {
    uint32_t now_ms, imu_ms, range_ms, flow_ms, flow_sequence, sensor_ms;
    uint8_t protocol, quality; /* 1 MicoLink; 2/3 MSP; raw quality byte */
    uint8_t batch_count, batch_index, sensor_sequence;
    bool imu_ok, range_ok, flow_ok, power_busy;
    bool have_sensor_clock;
    float roll, pitch, rate[3]; /* radians, radians/s; body axes */
    float slant_m, x, y; /* unscaled raw sensor frame, before axis or sign mapping */
};
struct stage_flow_cal {
    uint8_t state, reason, protocol, gap_detail;
    uint32_t pairs, elapsed_ms;
    float raw[2]; /* divide known metres by abs(raw) to obtain native scale */
    uint32_t start_ms, last_flow_ms, last_flow_sequence, last_imu_ms;
    float previous_height, previous[2], angle_travel[3]; /* signed net angle since START, rad */
    bool have_flow, have_imu, have_sensor_clock, initial_batch;
    uint8_t expected_index, batch_size, sensor_sequence, window_groups;
    uint32_t last_sensor_ms, window_start_ms, window_frames;
    uint32_t rate_check_ms, rate_check_pairs; /* MSP integrated stream health only */
    float pending[2], lowest[2], highest[2];
    /* Rotation calibration (the INAV method): the craft is tilted back and forth
     * in place; a pure rotation makes the camera see exactly the body rotation,
     * so the flow scale and axis mapping follow from flow against gyro, with no
     * marked distance. Per batch window: raw flow (u, v) and gyro angle
     * (A = pitch, B = -roll, the estimator's sign convention), the gyro
     * window shifted back by each candidate exposure delay. A window with a
     * bad sample (tilt, range, flow quality, gap) is skipped, not fatal;
     * reason then holds why the run is waiting. */
    bool rotation, rot_bad, rot_open, rot_have_h;
    uint8_t rot_head, rot_count, rot_frames, win_frames;
    uint8_t rot_dt[CAL_ROT_RING];
    uint32_t rot_end_ms[CAL_ROT_RING], rot_prev_ms, timeout_ms;
    float rot_a[CAL_ROT_RING], rot_b[CAL_ROT_RING], rot_prev_h;
    uint32_t skipped;
    float rate_min, yaw_max, climb_max, low_max_m, high_min_m;
    float tilt_max, spin_max, range_max_m;
    float window_u, window_v, window_slant, travel_a, travel_b;
    float s_uu, s_vv;
    float s_ua[CAL_ROT_DELAYS], s_ub[CAL_ROT_DELAYS], s_va[CAL_ROT_DELAYS], s_vb[CAL_ROT_DELAYS];
    float s_aa[CAL_ROT_DELAYS], s_bb[CAL_ROT_DELAYS];
    /* v3.4 per-axis gated sums: pitch-active windows feed *_a, roll-active
     * windows feed *_b, and active in-band windows feed g_* for orthogonal
     * 2x2 mounting-yaw decoupling (unbiased by diagonal wrist motion or
     * height-varying lever-arm magnification). */
    float s_uu_a[CAL_ROT_DELAYS], s_vv_a[CAL_ROT_DELAYS];
    float s_uu_b[CAL_ROT_DELAYS], s_vv_b[CAL_ROT_DELAYS];
    uint32_t pairs_a[CAL_ROT_DELAYS], pairs_b[CAL_ROT_DELAYS];
    float g_aa[CAL_ROT_DELAYS], g_ab[CAL_ROT_DELAYS], g_bb[CAL_ROT_DELAYS];
    float g_aah[CAL_ROT_DELAYS], g_aahh[CAL_ROT_DELAYS], g_bbh[CAL_ROT_DELAYS], g_bbhh[CAL_ROT_DELAYS];
    float g_abh[CAL_ROT_DELAYS], g_abhh[CAL_ROT_DELAYS];
    float g_ua[CAL_ROT_DELAYS], g_ub[CAL_ROT_DELAYS], g_va[CAL_ROT_DELAYS], g_vb[CAL_ROT_DELAYS];
    float g_uah[CAL_ROT_DELAYS], g_ubh[CAL_ROT_DELAYS], g_vah[CAL_ROT_DELAYS], g_vbh[CAL_ROT_DELAYS];
    /* Two-height rotation calibration: rotating the craft about a pivot dz
     * above/below the lens introduces sideways lever-arm motion so the camera
     * sees rotation scaled by (1 + dz / h). Weighting the sums by 1/h and
     * 1/h^2 separates flow scale from dz across low and high bands. cell
     * tracks radians turned in each (height, axis) band; skip_why counts
     * skipped windows by reason (enum cal_reason). */
    float s_aah[CAL_ROT_DELAYS], s_aahh[CAL_ROT_DELAYS], s_bbh[CAL_ROT_DELAYS], s_bbhh[CAL_ROT_DELAYS];
    float s_uah[CAL_ROT_DELAYS], s_ubh[CAL_ROT_DELAYS], s_vah[CAL_ROT_DELAYS], s_vbh[CAL_ROT_DELAYS];
    float cell[4];
    uint16_t skip_why[CAL_GROUND + 1];
};
/* Rotation calibration result: axis map (bit 0 swap, 1 invert forward,
 * 2 invert right), forward native scale in 1e-6 (rad, or rad/s for rate
 * protocols, per count), the fraction of the rotation the fit explains
 * (permille), the rotation covered about each axis (degrees), the exposure
 * delay that fits best (ms), the right-axis scale relative to forward
 * (permille) and the windows skipped. False until usable data. */
struct stage_cal_rotation_fit {
    int32_t map, scale_micro, fit_permille, travel_a_deg, travel_b_deg;
    int32_t delay_ms, right_permille, skipped;
};
bool stage_cal_rotation_result(const struct stage_flow_cal *c, struct stage_cal_rotation_fit *out);
/* v3.3 two-height rotation, CAL,8: the joint fit of scale and pivot height per
 * axis at the map and delay above. cell_deg: degrees turned in the four cells
 * (low pitch, low roll, high pitch, high roll; low is a range up to
 * CAL_ROT_LOW_MAX, high from CAL_ROT_HIGH_MIN); fit: the worse axis' share of
 * the flow the rotation explains (permille); se: the worse axis' relative
 * standard error of the scale (permille); lever: pivot height above the lens
 * per axis (mm, + above); yaw: the lens' mounting yaw against the body axes
 * from the cross terms (0.01 deg); separated: the heights differed enough to
 * tell the scale from the pivot. skip: windows left out for tilt, spin, range,
 * flow quality and gaps. */
#define CAL_ROT_LOW_MAX .75f
#define CAL_ROT_HIGH_MIN .95f
#define CAL_ROT_CELL_DEG 540
struct stage_cal_rotation_detail {
    int32_t map, scale_micro, right_permille, delay_ms, fit_permille, se_permille;
    int32_t lever_mm[2], yaw_cdeg, separated;
    int32_t cell_deg[4];
    int32_t skip[5];
};
bool stage_cal_rotation_detail(const struct stage_flow_cal *c, struct stage_cal_rotation_detail *out);
void stage_cal_start_rotation(struct stage_flow_cal *c,unsigned protocol,uint32_t now);
void stage_cal_start(struct stage_flow_cal *c,unsigned protocol,uint32_t now);
void stage_cal_abort(struct stage_flow_cal *c,unsigned reason);
void stage_cal_rot_gap(struct stage_flow_cal *c);
void stage_cal_sample(struct stage_flow_cal *c,const struct stage_cal_sample *sample);
void stage_cal_finish(struct stage_flow_cal *c);

/* ---- In-flight optical-flow calibration ----
 * In step 5 hover (flow not driving position), rocking fore-aft and left-right
 * turns the craft about its own centre of gravity, eliminating hand-held pivot
 * lever error. The estimator (stage_control.c) forms one window per flow batch
 * and passes raw flow (u, v) alongside candidate-delay compensated body motion
 * (gyro + down-offset lever + yaw lever + band-passed accel translation).
 * The fit estimates map, scale, right/forward ratio and delay; results are
 * reported only and never auto-written.
 * Acceptance: yaw rate below 20 deg/s, active roll/pitch rate above threshold,
 * >= 50 active windows per axis, and residual fitness / split-half metrics. */
enum { CAL_AIR_MIN_ACTIVE = 50, CAL_AIR_BLOCK_MS = 2000 };
#define CAL_AIR_RATE_MIN .349066f /* rad/s, 20 deg/s */
#define CAL_AIR_YAW_MAX .349066f
struct stage_flow_air_sums {
    float s_uu, s_vv, s_tt; /* s_tt: sum of window length^2, s^2 (mean squared rate residual) */
    float s_ua[CAL_ROT_DELAYS], s_ub[CAL_ROT_DELAYS], s_va[CAL_ROT_DELAYS], s_vb[CAL_ROT_DELAYS];
    float s_aa[CAL_ROT_DELAYS], s_bb[CAL_ROT_DELAYS];
    uint32_t pairs;
};
/* One window of the air calibration: raw flow u, v, its length (s), and per
 * candidate delay the body motion as angles (a: pitch side, b: minus roll,
 * the rotation calibration's convention, lever arm and translation already
 * in); rate_a/rate_b/rate_yaw are the gyro rates over the window (delay 0)
 * for the activity test; trans_a/trans_b the translation part of a/b at
 * delay 0 (reported share). */
struct stage_cal_air_window {
    float u, v, seconds, rate_a, rate_b, rate_yaw, trans_a, trans_b;
    float a[CAL_ROT_DELAYS], b[CAL_ROT_DELAYS];
};
struct stage_flow_air {
    uint8_t state, reason; /* cal_state; reason: why the last window was not taken (0 taken) */
    bool have, first, flying; /* flying: set by the link each pass (step 5 airborne); windows wait otherwise */
    uint32_t start_ms, elapsed_ms, group_ms, group_start, last_ms, last_seq;
    float u, v;            /* raw flow of the open window (angle units of the protocol) */
    uint32_t skipped, quiet, active_a, active_b;
    float rate_min;        /* rad/s counting as rocking (v3.2: parameter 126; 0 = CAL_AIR_RATE_MIN) */
    float rot_e, trans_e;  /* energy of the gyro part and of the translation part (delay 0) */
    struct stage_flow_air_sums all, half[2];
    /* Windows the estimator formed, waiting for the link's stage_cal_air_drain. */
    struct stage_cal_air_window pending[4];
    uint32_t pending_ms[4];
    uint8_t pending_n;
};
/* Result: map, forward scale 1e-6, fit permille (share of the flow the motion
 * explains), delay ms, right/forward permille; ArduPilot fitness per axis
 * (0.001 (rad/s)^2, -1 none); relative standard error of the two scales
 * (permille, the larger); half-to-half difference of the forward scale and
 * of the right/forward ratio (permille, -1 until both halves have data);
 * translation share of the compensated motion (permille, amplitude). */
struct stage_cal_air_fit {
    int32_t map, scale_micro, fit_permille, delay_ms, right_permille;
    int32_t fitness_a, fitness_b, se_permille, split_permille, split_right_permille, trans_permille;
};
void stage_cal_air_start(struct stage_flow_air *a, uint32_t now);
void stage_cal_air_window(struct stage_flow_air *a, const struct stage_cal_air_window *w, uint32_t now);
bool stage_cal_air_result(const struct stage_flow_air *a, struct stage_cal_air_fit *out);
/* Ends the collection: READY with a fit and both axes at CAL_AIR_MIN_ACTIVE,
 * else it keeps collecting (reason CAL_TOO_SHORT). Returns the state. */
unsigned stage_cal_air_finish(struct stage_flow_air *a);
/* Takes the windows the estimator queued (stage_control.c air_close). */
void stage_cal_air_drain(struct stage_flow_air *a);
/* Queues one window (the estimator's side; at most 4 between drains). */
static inline void stage_cal_air_queue(struct stage_flow_air *a, const struct stage_cal_air_window *w, uint32_t now)
{
    if (a->pending_n < 4u) { a->pending[a->pending_n] = *w; a->pending_ms[a->pending_n++] = now; }
    else ++a->skipped;
}
#endif
