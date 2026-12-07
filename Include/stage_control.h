#ifndef STAGE_CONTROL_H
#define STAGE_CONTROL_H

#include "pid_trial.h"

/* Stage 1 (live attitude) and stage 2 (existing PID bench) do not use this
 * controller. Positive directions: right wing down, nose up, nose right,
 * climb, body forward and body right. Local XY: initial forward and right. */
enum { STAGE_FLOW_MAX_AGE_MS = 150, STAGE_FLOW_RESYNC_MS = 80, STAGE_RANGE_MIN_MM = 20 };
enum stage_mode {
    STAGE_MANUAL = 3, STAGE_HEIGHT, STAGE_MOVE, STAGE_BRAKE, STAGE_HOLD,
    STAGE_YAW, STAGE_LAND
};
enum stage_result {
    STAGE_OK, STAGE_INACTIVE, STAGE_BAD_MODE, STAGE_BAD_CONFIG,
    STAGE_BAD_RC, STAGE_BAD_IMU, STAGE_BAD_HEIGHT, STAGE_BAD_FLOW,
    STAGE_BAD_TIME, STAGE_LANDED, STAGE_LOW_THROTTLE_REQUIRED,
    /* 11..13 and 15 are link reasons (stage_link.h). */
    STAGE_CRASHED = 14 /* tipped over while powered: motors stopped */
};
/* Stage-local integer setup. A zero-initialised group selects its defaults.
 * Values use mm, mm/s, mrad or milli-gain; dwell is milliseconds. */
/* Velocity-loop integral of the position lock, milliradians of tilt per metre
 * of accumulated speed error. A stored 0 selects the default. */
enum { STAGE_WIND_GAIN_MAX = 200, STAGE_WIND_GAIN_DEFAULT = 60 };
/* Level trim: IMU mounting offset relative to the frame, 0.01 degree, +-10 degrees. */
enum { STAGE_TRIM_MAX_CDEG = 1000 };
/* Mixer limits in permille of the DShot range: motor idle under power and the
 * highest collective that still leaves room for attitude corrections. */
enum { STAGE_MOTOR_IDLE = 40, STAGE_COLLECTIVE_MAX = 900 };
extern const uint16_t stage_gain_limits[3][2]; /* P/I/D bounds in thousandths */
unsigned stage_rate_gain_errors(const struct rate_pid_gains rate[3]);
struct stage_tuning { uint16_t value[7][4], wind_gain; };
unsigned stage_tune_read(const struct stage_tuning *t, unsigned mode, int32_t out[4]);
bool stage_tune_write(struct stage_tuning *t, unsigned mode, const int32_t *values, unsigned n);
/* Default, minimum and maximum of one TUNE value; false outside the group. */
bool stage_tune_info(unsigned mode, unsigned index, int32_t out[3]);
/* Every group either all zero (defaults) or inside its bounds; wind gain bounded. */
bool stage_tuning_valid(const struct stage_tuning *t);
struct stage_config {
    struct rate_pid_gains rate[3];
    float hover; /* measured normalised collective [0,1] */
    float ground_height; /* level sensor height above ground when resting, m */
    struct stage_tuning tuning;
};
struct stage_input {
    uint32_t imu_ms;
    bool imu_ok, rc_ok, height_ok, xy_ok, baro_aided, xy_recovering;
    float angle[3], rate[3]; /* radians and radians/s, established roll/pitch/yaw signs */
    float right, forward, yaw; /* centred axes [-1,1] */
    /* Thrust knob [0,1] over its whole travel (receiver -100..+100); the
     * thrust is throttle * KNOB_THRUST_MAX at the manual level. */
    float throttle;
    float lift; /* self-centring climb stick [-1,1], up positive (height stages) */
    float height_knob; /* height-select knob [0,1] (HEIGHT_KNOB_CH) */
    float height, climb; /* level-compensated sensor height AGL in m, m/s up */
    float x, y, vx, vy; /* local ground frame, m, m/s. Origin chosen by estimator */
    /* Filled by stage_estimate: STAGE_FH_* bits, the height source (as
     * stage_fusion.source), a jump of 'height' this sample from a sensor
     * re-anchoring (the controller shifts its height target by it so the
     * craft does not move), and the earth-up acceleration (m/s^2, gravity
     * and bias removed; 0 without an accelerometer). */
    uint8_t health, height_source;
    float height_reset, accel_up;
    /* Level-frame horizontal acceleration (m/s^2, local x and y; 0 without an
     * accelerometer): with accel_up the earth-frame acceleration the crash
     * check and the touchdown of stepped thrust read for "at rest". */
    float accel_ne[2];
    /* Battery voltage per cell, V; 0 = unknown (no voltage compensation of
     * the hover thrust). Filled by the main loop, low-passed here. */
    float cell_v;
    /* Flow and accelerometer disagree on the direction of the velocity
     * change over FLOW_DIVERGE_MS (stage_estimate; a wrong flow sign): the
     * controller drops the flow levels at once (flow divergence). */
    bool flow_reversed;
};
struct stage_output {
    float target_rate[3], roll, pitch, yaw, height, climb, vx, vy, collective;
    uint16_t motors[4]; /* normalised DShot throttle (permille), NOT wire codes */
    float measured_yaw_rate; /* matched to target_rate[2] and controller.last_ms */
    bool braking, holding, heading_hold, saturated, yaw_rate_valid;
};
struct stage_controller {
    bool active, preview, braking, holding, heading_hold, height_hold, have_sample, vertical_pickup;
    bool rc_loss, loss_ramp;
    /* on_ground: height stage resting with motors stopped until the lift stick
     * goes up; takeoff: spool-up and assured climb to the take-off clearance.
     * knob_thrust: the hop (step 4), started on the ground, flies the thrust
     * knob. Any other manual control holds a thrust the lift stick changes in
     * steps (stepped()): pilot_manual when the mode switch chose it (step 5,
     * SWA down), else a sensor fallback. descend: SWA middle in step 5, a
     * steady descent to the ground ignoring the height knob. */
    bool on_ground, takeoff, knob_thrust, pilot_manual, descend;
    /* Stepped thrust: a step down is latched (repeats while held), a step up
     * waits for the stick to come back. */
    bool step_down, step_up;
    float step_s;
    /* knob_caught: the height knob owns the height target; knob_prev: its
     * height when it last owned it or when the stick took over (vertical()). */
    bool knob_caught;
    float knob_prev;
    /* v3.3 ground relax: the attitude the craft rested at, and how far (0..1)
     * the target has come back from it to the commanded one since lift-off. */
    float rest_angle[2], relax_blend;
    enum stage_mode resume_mode; /* mode to return to after a sensor fallback, 0 none */
    uint32_t height_seen_ms;     /* last valid height near the ground */
    bool height_seen_low;
    float resume_s, spool, crash_s;
    /* Planned ground speed and acceleration of the translation (horizontal()). */
    bool planned;
    float plan_vx, plan_vy, plan_ax, plan_ay, plan_zero_s;
    /* land_request: descend to the ground, stop the motors, end the run
     * (station STOP or low battery). The pilot may still descend faster
     * and steer; climbing and the knob are ignored. */
    bool land_request;
    /* Receiver loss: the stage it interrupted, and when the receiver came back. */
    enum stage_mode loss_mode;
    bool rc_back;
    uint32_t rc_back_ms;
    bool landing_flow_recent, landing_descended;
    enum stage_mode mode;
    enum stage_result reason;
    struct stage_config cfg;
    struct rate_pid pid[3];
    uint32_t last_ms;
    uint32_t loss_ms, loss_limit_ms;
    uint32_t landing_flow_ms;
    float loss_collective;
    float height_ref, x_ref, y_ref, yaw_ref, rest_s, contact_s, takeoff_clearance;
    float climb_integral, manual_stick, manual_collective;
    float climb_cmd; /* climb-rate target after the acceleration limit (CLIMB_ACCEL_UP/DOWN), m/s */
    float wind_x, wind_y; /* local-frame tilt trim in radians */
    /* Events for the beeper, the record and the station: stage_control sets
     * STAGE_EV_* bits, the link (stage_service) takes and clears them. */
    uint16_t events;
    /* In-flight step test (STEPT): kind 0 none, 1 climb rate, 2 height,
     * 3 horizontal speed, 4 position. phase counts the segments; any stick
     * or SWA input aborts (abort_reason). */
    struct stage_steptest { uint8_t kind, phase, abort_reason; float t, amplitude, offset;
        /* The stage it started in, the reference it moves, the heading
         * direction (kinds 3, 4) and the height knob at the start. */
        uint8_t mode; float base_h, base_x, base_y, dir_x, dir_y, knob;
        /* Paused by a stick beyond STEPT_STICK (abort_reason reads
         * STAGE_ST_PAUSED); pause_s tracks stick-centred recovery time;
         * quality holds STAGE_STQ_* bits at start. */
        bool paused; float pause_s; uint8_t quality; } steptest;
    struct stage_output output;
    /* target: selected stage mode (stage_link.target; stage_begin sets it to
     * the started mode): step 5 (STAGE_HEIGHT) relies on range (barometer acts
     * as a cross-check notice), steps 6-7 continue on either height sensor.
     * degrade: why the craft flies below what was asked (enum stage_degrade).
     * seen_health: range/baro health bits already reported as events.
     * hover_initial: the hover thrust at the start (bounds the learning).
     * cell_v_lp: filtered cell voltage (V, 0 unknown). tilt_err_s: time the
     * attitude has been far from its target (crash check). accel_lp: |accel_up|
     * low-passed for the range-free touchdown detector. no_takeoff: a height
     * sensor is bad, a resting run stays parked. */
    enum stage_mode target;
    uint8_t degrade, seen_health;
    bool no_takeoff;
    float hover_initial, cell_v_lp, tilt_err_s, accel_lp;
    /* flying_s: time the motors have carried the craft off its rest (crash
     * checks and low-battery judgement wait TAKEOFF_GRACE_MS). accel_ef_lp:
     * earth-frame acceleration (gravity removed) through a 1 Hz low-pass.
     * baro_noticed: step 5 reported its barometer fault (notice only). */
    float flying_s, accel_ef_lp[3];
    float tumble_s; /* time the rate has been beyond TUMBLE_RATE (tumble check) */
    bool baro_noticed;
    /* Flow divergence detector state: tilt_ax/ay is the level-frame
     * acceleration commanded by the previous output; diverge_s tracks how
     * long divergence holds, diverge_v0 is the initial ground speed;
     * flow_diverged latches fallback to height hold until SWA goes down
     * or the run ends. */
    float tilt_ax, tilt_ay, diverge_s, diverge_v0;
    bool flow_diverged;
    uint8_t diverge_cause; /* v3.5 F2: 0 none, 1 runaway, 2 overspeed losing, 3 flow vs accel reversed */
    /* v3.4 post-liftoff optical-flow acquisition bridge: avoids a false
     * STAGE_DEG_FLOW alarm at 18 cm while FLOW_GOOD_MS is still locking. */
    bool flow_acquired;
    float flow_wait_s;
    /* v3.5 F3: anti-bounce touchdown state (2 Hz signed rate LPF, Stage-1
     * ground-contact timer and monotonic thrust-unload ratchet while resting). */
    float touch_rate_lp[2], ground_contact_s, touch_unload;
    /* v3.5 F4: 5 Hz low-pass fused velocity derivative damping (VEL_XY_D). */
    float vel_prev_x, vel_prev_y, vel_d_x, vel_d_y;
    bool vel_d_init;
};
enum stage_degrade {
    STAGE_DEG_NONE, STAGE_DEG_FLOW, /* flow lost: height hold */
    STAGE_DEG_RANGE,  /* range bad: height hold on the barometer (steps 6-7) */
    STAGE_DEG_BARO,   /* barometer bad: height hold on the range (steps 6-7) */
    STAGE_DEG_STEPPED, /* height lost (step 5: either sensor): stepped thrust */
    STAGE_DEG_DIVERGE  /* flow diverging: height hold until SWA goes down and back up */
};
/* Step test codes: refusal (STEPT reply) and abort reason (steptest.abort_reason). */
enum stage_steptest_code {
    STAGE_ST_OK, STAGE_ST_STICK, STAGE_ST_SWITCH, STAGE_ST_DEGRADE, STAGE_ST_STATION,
    STAGE_ST_ENDED, STAGE_ST_INACTIVE, STAGE_ST_LEVEL, STAGE_ST_UNSTEADY, STAGE_ST_BUSY,
    STAGE_ST_KIND,
    /* Step-test refusal/abort detail codes: 1 STICK = beyond STEPT_STICK at
     * start; 7 LEVEL = current flight level does not support this kind. */
    STAGE_ST_KNOB,     /* 11 step 5: the height knob turned (abort) */
    STAGE_ST_PAUSED,   /* 12 a stick beyond STEPT_STICK: paused (abort_reason while running) */
    STAGE_ST_GROUND,   /* 13 not in the air (resting or taking off) */
    STAGE_ST_LANDING,  /* 14 landing or descending */
    STAGE_ST_FLOW,     /* 15 kinds 3-4: flow not valid */
    STAGE_ST_UNLOCKED  /* 16 kinds 3-4: position not locked */
};
/* Step test data quality at the start (STEPT reply, 5th value). */
enum { STAGE_STQ_CLIMB = 1 /* climb >= 0.1 m/s */, STAGE_STQ_SPEED = 2 /* ground speed >= 0.15 m/s */,
       STAGE_STQ_HEIGHT = 4 /* height not yet captured */ };
/* steptest.phase: 0 idle (or aborted), 1..4 running segments, 5 completed. */
enum { STAGE_ST_DONE = 5 };
/* Reference cell voltage of the stored hover thrust (parameter 131): the
 * learned value is normalised to it; the feedforward scales by REF/cell_v. */
#define STAGE_HOVER_CELL_REF 3.8f
enum stage_event {
    STAGE_EV_DEGRADE = 1,      /* one level lower, still automatic */
    STAGE_EV_STEPPED = 2,      /* fell to stepped thrust: the pilot must take over */
    STAGE_EV_RECOVER = 4,      /* a sensor came back, the level returned */
    STAGE_EV_BATTERY_LAND = 8, /* low battery: automatic landing started */
    STAGE_EV_RC_LOSS = 16,     /* receiver lost: failsafe descent started */
    STAGE_EV_CRASH = 32,       /* tipped over or tumbled: motors stopped */
    STAGE_EV_STEPTEST = 64,    /* a step test started, finished or aborted */
    STAGE_EV_BARO_NOTICE = 128, /* step 5: barometer bad, notice only (the range keeps the height) */
    STAGE_EV_RATE_SPIKE = 256,  /* a rate beyond TUMBLE_RATE began: reported only; a sustained upset one stops (CRASH) */
    STAGE_EV_BATTERY_WARN = 512, /* the filtered cell voltage fell below BATTERY_WARN_CELL: notice (screen, lights, beeps) */
    STAGE_EV_FLOW_DIVERGE = 1024, /* position ran away from lock: dropped to height hold until SWA down */
    STAGE_EV_GROUND = 2048, /* live start: this run's resting range differs from the stored one by more than TOUCH_HEIGHT (flies on this run's) */
    STAGE_EV_PREARM_WARN = 4096 /* live start: a start check only warned (FUSE [23] says which) */
};
/* Takes and clears the pending events (beeper, record, station). */
uint16_t stage_control_take_events(struct stage_controller *c);
/* Hover thrust learned in this run, normalised to STAGE_HOVER_CELL_REF
 * ([0,1]; the configured value until learning has moved it). The station
 * shows it; the pilot adopts it as parameter 131 (permille), also in flight. */
float stage_hover_learned(const struct stage_controller *c);
void stage_adopt_hover(struct stage_controller *c, float hover); /* PAR 131 in flight, bumpless */
/* Starts a step test (kind 1 climb rate m/s, 2 height m, 3 horizontal speed
 * m/s, 4 position m; amplitude 0 = 0.3). The caller has checked that SWA is
 * at the top. Returns STAGE_ST_OK or a refusal code. */
enum stage_steptest_code stage_steptest_start(struct stage_controller *c, unsigned kind,
                                              float amplitude, const struct stage_input *in);
void stage_steptest_abort(struct stage_controller *c, enum stage_steptest_code why);
static inline bool stage_steptest_running(const struct stage_controller *c)
{ return c->steptest.kind && c->steptest.phase >= 1u && c->steptest.phase < STAGE_ST_DONE; }
/* Run on the single owner task. The caller owns ESC arbitration and DShot
 * transport, checks IMU and receiver freshness even between IMU samples, and
 * must exclude the bench PID and all unrelated motor producers. */
enum stage_result stage_begin(struct stage_controller *c, enum stage_mode mode,
                              bool preview, const struct stage_config *cfg,
                              const struct stage_input *in);
enum stage_result stage_switch(struct stage_controller *c, enum stage_mode mode,
                               const struct stage_input *in);
/* Thrust the knob sets in the hop (step 4): 0..KNOB_THRUST_MAX over its travel. */
float stage_knob_thrust(float t);
enum stage_result stage_update(struct stage_controller *c, const struct stage_input *in);
/* Latched airborne receiver loss. Keep feeding real IMU timestamps and fresh
 * feedback. STAGE_OK means the bounded descent/ramp is still running. */
enum stage_result stage_rc_loss(struct stage_controller *c, const struct stage_input *in);
void stage_end(struct stage_controller *c, enum stage_result reason);
/* Ask an airborne height stage to land and end (STAGE_LANDED). Returns false
 * when this run cannot land by itself (hop, manual, preview or resting), in
 * which case the caller ends it. */
bool stage_land(struct stage_controller *c);
/* Height (m above the sensor's zero) the knob selects in the height stages:
 * up to 2 % of travel is the ground, then linear to 5 m above it. */
float stage_knob_height(const struct stage_controller *c, float t);

/* Calibrate axes using straight-line displacement. After remapping, the two
 * positive flow components mean apparent vehicle motion forward/right.
 * Angular units per native count: rad for MSP integrated displacement, rad/s
 * for a sensor publishing angular velocity. Provide the mode actually verified
 * for that sensor. A zero scale disables horizontal output. */
struct stage_flow_config {
    float scale;
    uint8_t axis_map; /* bit 0 swap, bit 1 invert forward, bit 2 invert right */
    bool integrated;
    float offset_forward, offset_right, offset_down; /* sensor relative to CG, metres */
    /* Resting sensor height above the ground, m (the stored ground height,
     * CFG/parameter 132; 0 = not set). A valid range at or below its 2 cm
     * minimum distance can only mean the craft is (almost) on the ground: it
     * reads as this height (at least the minimum), not as a lost range. */
    float ground;
};
struct stage_observation {
    uint32_t range_ms, flow_ms, baro_ms, flow_sequence;
    bool range_valid, flow_valid, baro_valid, have_flow_sequence;
    bool flow_time_uncertain;
    uint8_t flow_quality; /* Native diagnostic byte, before flight acceptance. */
    uint8_t flow_transport; /* A bad physical report is NORMAL with flow_valid=false. */
    float slant_m, raw_x, raw_y, pressure_pa;
    /* v3.1 fusion inputs, sampled with the IMU: body-frame specific force
     * (m/s^2, after the accelerometer calibration) and the raw magnetometer
     * (after hard/soft-iron calibration, any consistent unit). Both use the
     * stage body axes forward, right, down: level and at rest accel reads
     * (0, 0, -9.81). From the GY-87 sensor axes (x forward, y left, z up):
     * accel = (ax, -ay, -az) * 9.80665 / 4096 at +-8 g; the magnetometer
     * takes the same sign change once mapped onto the MPU axes. Set
     * accel_valid with every fresh IMU sample: without it the estimator keeps
     * the round-1 behaviour (no inertial bridging). Set mag_valid only while a
     * magnetometer calibration is stored. */
    float accel[3], mag[3];
    uint32_t mag_ms;
    bool accel_valid, mag_valid;
};
enum stage_flow_transport {
    STAGE_FLOW_TRANSPORT_NORMAL, STAGE_FLOW_TRANSPORT_GAP, STAGE_FLOW_TRANSPORT_EMPTY
};
enum { STAGE_GYRO_HISTORY=64, STAGE_HVEL_HISTORY=32, STAGE_GROUND_PROBE=50 };
/* rate: body rates rad/s; vel: the accelerometer's band-passed ground
 * velocity in the heading frame (forward, right; m/s), for the air
 * calibration's translation term (0 without an accelerometer). */
struct stage_gyro_sample { uint32_t ms; float rate[3], vel[2]; };
/* v3.5 F1: delayed fused horizontal velocity ring (128 ms at 250 Hz) so each
 * optical-flow frame is compared against the prediction at its exposure time. */
struct stage_hvel_sample { uint32_t ms; float vx, vy; };
struct stage_flow_air; /* stage_flow_cal.h */
/* Sensor fusion report, filled by stage_estimate.
 * Vertical: one filter over accelerometer (prediction), range (main
 * correction near the ground) and barometer (backup, cross-check).
 * Horizontal: accelerometer prediction corrected by optical flow.
 * Heading: gyro corrected slowly by the magnetometer when it is trusted. */
struct stage_fusion {
    float h, v;              /* height above ground m, climb m/s (fused) */
    float accel_up;          /* m/s^2 earth-up, gravity and bias removed */
    float accel_bias;        /* m/s^2, estimated vertical accelerometer bias */
    float baro_offset;       /* m: barometric height minus height above ground */
    float range_innov, baro_innov; /* m, last innovation of each */
    float hvx, hvy;          /* m/s fused horizontal velocity (local frame) */
    float mag_heading;       /* rad, tilt-compensated; valid when mag_ok */
    float vib[3];            /* m/s^2 accelerometer standard deviation, 1 s window */
    uint16_t clip;           /* accelerometer samples at full scale, this run */
    uint8_t source;          /* height source: 0 none, 1 range+baro, 2 range, 3 baro */
    uint8_t health;          /* STAGE_FH_* bits */
    uint8_t inject;          /* fault injection mask: bit0 range, bit1 baro, bit2 flow */
    bool mag_ok;
};
enum stage_fusion_health {
    STAGE_FH_RANGE_BAD = 1, STAGE_FH_BARO_BAD = 2, STAGE_FH_FLOW_BAD = 4,
    STAGE_FH_VIBRATION = 8, STAGE_FH_RANGE_STUCK = 16, STAGE_FH_RANGE_DISAGREE = 32,
    STAGE_FH_MAG_BAD = 64, STAGE_FH_BARO_DISAGREE = 128
};
/* FINJ: mask bits as stage_fusion.inject; cleared by itself after this long. */
enum { STAGE_INJECT_MASK = 7, STAGE_INJECT_MS = 10000 };
/* A fault judged with confirmation times both ways (blunt detection). */
struct stage_fault { float bad_s, good_s; bool bad; };
enum stage_flow_decision {
    STAGE_FLOW_NONE, STAGE_FLOW_ACCEPT, STAGE_FLOW_ANCHOR, STAGE_FLOW_SKIP, STAGE_FLOW_DT,
    STAGE_FLOW_HISTORY, STAGE_FLOW_SPEED, STAGE_FLOW_QUALITY, STAGE_FLOW_HEIGHT, STAGE_FLOW_CONFIG,
    STAGE_FLOW_GATE, /* frame dropped: velocity beyond FLOW_GATE_MMS from the accelerometer prediction */
    STAGE_FLOW_RATE  /* frame dropped: flow rate beyond FLOW_MAX_RATE (more than the sensor measures) */
};
struct stage_estimator {
    bool started, have_range, have_flow, height_valid, xy_valid;
    bool mag_low; /* below MAG_ALIGN_HEIGHT: magnetometer not used (not a fault) */
    bool range_anchor, flow_anchor, have_base_sequence, flow_recovering;
    uint32_t imu_ms, range_ms, flow_ms;
    /* range_ms/flow_ms are the actual timestamps of the last accepted
     * estimates, independent from a frame used only to rebase an interval. */
    uint32_t range_base_ms, flow_base_ms, flow_base_sequence;
    float range_base_height;
    struct stage_observation pending; /* at most one newer UART frame per source */
    bool pending_range, pending_flow;
    float slant, height, climb, x, y, vx, vy, motion_time;
    float fvx, fvy; /* velocity handed to control: low-passed when FLOW_FILTER_MS > 0 */
    bool flow_quality_low;      /* quality fell below the floor; needs the resume level */
    uint8_t glitch_count;       /* consecutive range frames at a new level */
    float glitch_height;
    struct stage_gyro_sample gyro[STAGE_GYRO_HISTORY];
    unsigned gyro_head, gyro_count;
    uint8_t flow_decision;
    struct stage_fusion fusion;
    /* Vertical fusion state (stage_control.c): fusion.h, v, accel_bias and
     * baro_offset are the filter state; zb is barometric height (m above the
     * first sample); ib_h/ib_v is an accel+baro reference height. */
    bool fuse_init, baro_init, offset_valid, accel_ok, stuck, range_bad, flow_once, hvalid;
    bool mag_init, rdis_now;
    uint32_t range_seen_ms, range_fused_ms, baro_ms, baro_seen_ms, baro_seen_fresh, inject_until, flow_seen_ms;
    float baro_p0, zb, ib_h, ib_v, rec_h, range_good_s, glitch_ib, reset_acc;
    /* Stuck range detection: time of the commanded stretch, the accelerometer's
     * height (stuck_ib) and climb (stuck_ib0) since its start, the range then. */
    float stuck_s, stuck_ib, stuck_ib0, stuck_range, fuse_s;
    /* The controller's climb target, m/s (the link sets it each pass; 0
     * with no run): a stuck range is judged only while it commands motion. */
    float climb_cmd;
    struct stage_fault range_timeout, range_disagree, baro_timeout, baro_disagree;
    /* Horizontal: fused position and earth-frame accelerometer bias. */
    float hx, hy, hbx, hby, flow_good_s, flow_unseen_s;
    /* v3.5 F1: time-aligned velocity history for delayed optical-flow fusion. */
    struct stage_hvel_sample hvel[STAGE_HVEL_HISTORY];
    uint8_t hvel_head, hvel_count;
    uint32_t flow_mid_ms;
    /* Heading: gyro yaw of this sample, its slow magnetometer correction,
     * the magnetic heading offset and the reference field strength. */
    float yaw_raw, yaw_corr, mag_offset, mag_ref;
    float mag_inc_ref; /* reference inclination (field to earth down), rad, taken with mag_ref */
    uint16_t mag_count;
    uint32_t mag_seen_ms;
    /* Innovation noise of range and barometer, learned in steady stretches
     * (mean square, m^2, and the seconds it has been learning): the
     * disagreement gates are NOISE_GATE_MULT times its root. */
    float range_noise_var, range_noise_s, baro_noise_var, baro_noise_s;
    /* Flow frames dropped by the innovation gate or the rate limit since
     * the estimator started (a counter, wraps; GUARD reports it). */
    uint16_t flow_gate_count;
    /* Flow against accelerometer over FLOW_DIVERGE_MS: acc_v is the
     * accelerometer's level-frame velocity change (bias removed) since the
     * fused velocity became valid; every 100 ms an accepted flow frame stores
     * (time, flow velocity, acc_v). flow_reversed: over the window the two
     * velocity changes point opposite ways by more than 2 x FLOW_GATE_MMS. */
    struct stage_flow_mark { uint32_t ms; float fx, fy, ax, ay; } flow_marks[16];
    uint8_t flow_mark_head, flow_mark_count;
    float acc_vx, acc_vy;
    bool flow_reversed;
    /* Air calibration of the flow (stage_flow_cal.h): the link points this
     * at its accumulator (kept across estimator restarts); the band-pass of
     * the heading-frame acceleration into velocity (two 2 s stages). */
    struct stage_flow_air *air;
    float air_v1[2], air_lp[2];
    /* Last second of valid range frames (mm, level-compensated, before
     * blind-zone substitution) for resting height measurement at START. */
    struct stage_ground_probe { int16_t mm[STAGE_GROUND_PROBE]; uint32_t ms[STAGE_GROUND_PROBE]; uint32_t last_ms;
                                uint8_t head, count; } ground_probe;
};
/* Reset magnetometer reference (strength, inclination) and heading alignment
 * so they are re-acquired aloft on each live start. */
void stage_estimate_mag_restart(struct stage_estimator *s);
/* Median of the range frames of the last second (mm) and the spread of
 * their middle half; -1 with fewer than 25 frames. */
int stage_ground_measure(const struct stage_estimator *s, uint32_t now, int32_t *spread_mm);
/* Call with each fresh IMU sample. Timestamp age and distinct sensor samples
 * are checked independently. Fills the derived feedback fields in 'in'. */
void stage_estimate(struct stage_estimator *s, const struct stage_flow_config *cfg,
                    const struct stage_observation *obs, struct stage_input *in);
#endif
