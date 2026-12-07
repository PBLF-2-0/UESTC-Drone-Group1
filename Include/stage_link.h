#ifndef STAGE_LINK_H
#define STAGE_LINK_H
#include "stage_control.h"
#include "stage_flow_cal.h"
#include <stddef.h>

enum stage_op { ST_CAP=1, ST_GET, ST_MAP, ST_CFG, ST_FLOW, ST_TAKE, ST_GAINS, ST_START, ST_MODE, ST_STOP, ST_PING, ST_TRACE, ST_OFFSET, ST_TUNE, ST_PERF, ST_CAL, ST_ANCHOR, ST_YRATE, ST_WIND, ST_TRIM, ST_STORE, ST_MOTOR, ST_PERI, ST_FREC, ST_PAR, ST_PARS,
                ST_FUSE, ST_STEPT, ST_FINJ, /* estimation and step-test commands */
                ST_ACAL, ST_MCAL /* sensor calibration commands */ };
/* CAP capability mask: bits 3..9 stage modes, bit 10 settings kept in board Flash (TRIM,
 * STORE), bit 11 single-motor check (MOTOR), bit 12 peripheral status (PERI) and the
 * peripheral settings J/M/O/P/X/Z of the binary link. */
enum { STAGE_CAPS = 1016 | 1024 | 2048 | 4096 | 8192 | 16384 | 32768 };
/* Bit 15: ACAL, MCAL, extended FREC, START refusal 18 and 0x55 flight-record
 * frames. Extended calibration subcommands:
 *   ACAL,4,face  redo one face (1..6 = +X,-X,+Y,-Y,+Z,-Z, the faces bitmap's
 *                order): its poses are dropped, the other faces kept, state
 *                back to 1 until all six are in. Reply: the 18 ACAL values.
 *   MCAL,4       fit without saving. Reply: the 18 MCAL values (state 2
 *                passed, 3 refused; the fit in 6..15). Collection continues.
 *                MCAL,2 afterwards saves a passing fit exactly as shown;
 *                after a refused fit (or none) it refits and saves if that passes.
 *   Both: status 3 while locked, status 2 with CAL_REASON_POINTS when no
 *   session is open. Details: Include/sensor_cal.h. */
/* Bit 14 (v3.1): the parameter table. PAR,id reads id, value, default, min,
 * max, kind; PAR,id,value writes it (refused with status 3 during a live run
 * or a bench run; kept in board Flash like every setting). Ids 0.. are the
 * flight parameters of stage_params.h (kind 0). Aliases of older settings:
 * 100 + 4*group + index the per-stage TUNE values (kind 1; group 0 = stage 3),
 * 130 the wind trim gain (kind 2, 0 = default), 131 hover thrust permille and
 * 132 resting height mm (kind 3, 0 = not measured). PARS,start returns start,
 * the parameter count and up to 12 values of ids start.. (kind 0 only). */
enum { STAGE_PAR_TUNE = 100, STAGE_PAR_WIND = 130, STAGE_PAR_HOVER = 131, STAGE_PAR_GROUND = 132,
       STAGE_PARS_BATCH = 12 };
/* Bit 13: on-board flight records. FREC,k (1 newest .. 48) returns k, sequence
 * (0: none), started_ms, mode, preview, rows, duration_ms, end_reason, dropped,
 * complete (1 summary, 0 cut short, -1 recording), and since bit 15: exported
 * (0 no, 1 confirmed, 2 discarded), overwritten (bit 0 its oldest rows are
 * gone, bit 1 the ring overwrote it before it was exported, bit 2 nothing is
 * left), bytes left, row format (3 old slot, 4 ring), first row left.
 * Download with binary 'F' k (token: first row, stamp: row-type mask).
 * Bit 15 also: FREC,0 summary (flight_recorder.h, 13 values); FREC,1,seq
 * export-confirm and FREC,2,seq discard (only the record header's exported
 * byte is programmed; reply 1|2, seq). */
enum { STAGE_FREC_VALUES = 15, STAGE_FREC_SUMMARY = 13, STAGE_FREC_LIST = 48 };
/* In-flight optical-flow calibration via CAL: CAL,4 starts (live step 5 run
 * only, else status 2 with reason 2 BAD_MODE; windows wait until airborne),
 * CAL,5 reads, CAL,6 finishes (READY once both axes have 50 active windows,
 * else keeps collecting), CAL,7 clears. Reply carries 18 values: state,
 * reason, elapsed ms, active windows pitch/roll, quiet/skipped windows, and
 * fit values (map, forward scale 1e-6, fit permille, delay ms, right/forward
 * permille, residual fitness pitch/roll, scale SE permille, split-half deltas,
 * translation share permille). Never auto-written to FLOW. */
enum { STAGE_CAL_AIR_START = 4, STAGE_CAL_AIR_READ, STAGE_CAL_AIR_FINISH, STAGE_CAL_AIR_CLEAR, STAGE_CAL_AIR_VALUES = 18 };
/* v3.3 CAL,8: the two-height rotation detail, 23 values: state, reason,
 * rotation run, fit available, map, scale x1e6, right/forward permille,
 * delay ms, fit permille, scale standard error permille, pivot height over
 * the lens forward/right mm, mounting yaw 0.01 deg, heights separated, four
 * coverage cells in degrees (low pitch, low roll, high pitch, high roll),
 * windows skipped for tilt, spin, range, flow quality, gaps. */
enum { STAGE_CAL_ROT_DETAIL = 8, STAGE_CAL_ROT_DETAIL_VALUES = 23 };
/* Estimation and diagnostic commands:
 * FUSE: 22 values: h mm, climb mm/s, vertical accelerometer bias mm/s^2,
 *   barometer offset mm, range innovation mm, barometer innovation mm,
 *   height source (0 none, 1 range+baro, 2 range, 3 baro), health
 *   (STAGE_FH_*), magnetic heading 0.01 deg, mag_ok, vibration x/y/z
 *   0.01 m/s^2, clip count, step test kind, phase (0 idle or aborted, 1-4
 *   running, 5 done), abort reason (stage_steptest_code), learned hover
 *   thrust permille (normalised to 3.8 V/cell), level flown (mode, 0
 *   inactive), degrade cause (stage_degrade), fault injection mask, events
 *   (STAGE_EV_*) since the previous FUSE.
 * STEPT,kind[,amplitude]: kind 1 climb rate mm/s, 2 height mm, 3 ground
 *   speed mm/s, 4 position mm (amplitude 0 or absent = 300). Replies kind,
 *   phase, amplitude; refused with status 2 and a stage_steptest_code.
 *   STEPT,0 aborts (reason 4 station). STEPT alone reads kind, phase, abort
 *   reason, segment time ms.
 * FINJ,mask: bit 0 range, bit 1 barometer, bit 2 flow read as invalid for
 *   10 s (FINJ,0 ends it), only while a run (live or preview) is active.
 *   Replies mask and ms left; FINJ alone reads them. */
/* Additional FUSE slots: [22] resting range measured at START (mm; 0 = stored
 * value), [23] pre-arm warnings (STAGE_PREARM_* bits), [24] packed Lift off
 * state (bits 0..3 state, 4..7 craft_block, 8..11 swd_block). */
enum { STAGE_FUSE_VALUES = 25 };
/* PERI reply, 19 values: keys (1 USER, 2 SW6, 4 SW7, 8 SW8), light ADC, RGB level,
 * RGB result, RGB errors, RGB7, RGB8, M1..M4 LED colours (0xRRGGBB), buzzer state,
 * screen (0 none, 1 on, 2 asleep, 3 fault), screen seconds left (-1 always on),
 * LED test colour, preferences (brightness | indicators << 4 | timeout << 8),
 * and since CAP bit 15 the beeper (beeper.h): patterns started by events (a
 * counter: show the banner when it changes), the last pattern (1 degrade,
 * 2 stepped thrust, 3 recovered, 4 low battery, 5 receiver lost, 6 crash),
 * repeats running (1 stepped, 2 battery, 4 receiver lost). */
enum { STAGE_PERI_VALUES = 19 };
/* MOTOR spins one motor at the fixed bench command for 100..2000 ms. */
enum { STAGE_MOTOR_MIN_MS = 100, STAGE_MOTOR_MAX_MS = 2000 };
enum { STAGE_REPLY_MAX=188, STAGE_REQUEST_MAX=80, STAGE_CLIENT_TIMEOUT=1200 };
/* Link reasons after the controller's. 13 also reports a low-battery landing;
 * 15 a landing the station asked for (STOP while airborne in a height stage).
 * The flight record keeps reasons in 4 bits: stay below 16. */
enum { STAGE_LINK_LOST=11, STAGE_ARM_LOW, STAGE_POWER_FAULT, STAGE_LAND_REQUEST=15 };
/* START refusal only (never a run reason): steps 5-7 with SWA below the top. */
enum { STAGE_SWITCH_UP=17 };
/* START refusal only: a live run (any step) whose planned record space
 * (parameter 85) holds an unexported record. The reply carries 18, that
 * record's sequence and its bytes (sequence 0: the recorder is still scanning). */
enum { STAGE_RECORD_UNEXPORTED=18 };
/* START refusal only: a live run with the resting cell voltage below
 * BATTERY_ARM_CELL (ArduPilot BATT_ARM_VOLT), or no voltage reading. The
 * reply carries 19 and the measured cell voltage in mV (0 unknown). */
enum { STAGE_BATTERY_LOW=19 };
/* START refusal: a pre-arm check enforced by PREARM_ENFORCE failed. The reply
 * carries 20, failed checks and warning checks (STAGE_PREARM_* bits). */
enum { STAGE_PREARM_REFUSED=20 };
/* Platform START refusals (via stage_context.start_block): unconfirmed
 * abnormal reset (watchdog, fault, brown-out), or PLL clock fallback to HSI. */
enum { STAGE_RESET_UNCONFIRMED=21, STAGE_CLOCK_FAULT=22 };
/* Pre-arm checks. ACCEL: no accelerometer calibration stored; GYRO: gyro bias
 * not ready; GROUND: resting range differs from stored value by > TOUCH_HEIGHT;
 * I2C: sensor bus errors in the last second before START. GROUND and I2C warn
 * only; ACCEL and GYRO refuse while their PREARM_ENFORCE bit is set. */
enum { STAGE_PREARM_ACCEL=1, STAGE_PREARM_GYRO=2, STAGE_PREARM_GROUND=4, STAGE_PREARM_I2C=8 };
enum { STAGE_ARGS_MAX=8 };
struct stage_request { uint16_t seq; uint8_t op, n; int32_t arg[STAGE_ARGS_MAX]; };
struct stage_reader { char line[STAGE_REQUEST_MAX]; uint8_t size; uint32_t last_ms; };
struct stage_setup {
    struct stage_tuning tuning;
    /* channel: roll, pitch, knob (hop thrust, then height), yaw, power
     * switch, lift stick (0 = none); reverse bit i inverts channel[i]. */
    uint8_t channel[6], reverse, takeover, flow_axis, flow_protocol;
    bool flow_verified, gains_verified;
    uint16_t hover, ground;
    int16_t offset_mm[3];
    uint32_t flow_micro;
    int16_t trim_cdeg[2]; /* roll, pitch level trim, subtracted from the estimate */
};
/* Persistence status reported by STORE; written by the motor task. */
struct stage_store { uint8_t source, pending; uint16_t result; uint32_t sequence; };
struct stage_cost {
    uint32_t calls, fresh, cycles, peak;
};
struct stage_perf {
    uint32_t span_ms;
    struct stage_cost sampling, control;
};
/* Standalone Lift off state machine. */
enum stage_liftoff_state {
    STAGE_LO_OFF = 0,       /* PARAM_LIFTOFF_MODE == 0 */
    STAGE_LO_WAIT_SWD_LOW,  /* boot or post-fault: SWD must be lowered first */
    STAGE_LO_WAIT_PREARM,   /* craft pre-arm checks not yet passing */
    STAGE_LO_STANDBY,       /* craft ready, SWD safely low: waiting for SWD up */
    STAGE_LO_WAIT_NEUTRAL,  /* SWD high & craft ready, waiting stick/knob/SWA neutral */
    STAGE_LO_ARMING,        /* SWD high + ready + neutral, counting LIFTOFF_ARM_MS */
    STAGE_LO_READY_GROUND,  /* armed on ground (or post-land standby awaiting lift stick up) */
    STAGE_LO_FLYING,        /* airborne in standalone Lift off run */
    STAGE_LO_LANDING        /* descending to land (SWA LAND / low battery / RC loss) */
};
enum stage_liftoff_block {
    STAGE_LO_BLK_NONE = 0,
    STAGE_LO_BLK_SWD_HIGH,  /* SWD was high on boot or after fault */
    STAGE_LO_BLK_BUSY,      /* bench / calibration / motor check busy */
    STAGE_LO_BLK_RESET,     /* unconfirmed abnormal reset or clock fault */
    STAGE_LO_BLK_POWER,     /* power / 3S fault */
    STAGE_LO_BLK_BATTERY,   /* cell voltage below BATTERY_ARM_CELL */
    STAGE_LO_BLK_RC,        /* receiver invalid */
    STAGE_LO_BLK_IMU,       /* IMU invalid or gyro bias not ready */
    STAGE_LO_BLK_RANGE,     /* range invalid or not resting on ground */
    STAGE_LO_BLK_CONFIG,    /* hover / ground / lift channel missing */
    STAGE_LO_BLK_FLOW_CAL,  /* SWA mode needs optical flow, calibration missing */
    STAGE_LO_BLK_RECORD,    /* unexported flight record while ring overwrite disabled */
    STAGE_LO_BLK_ACCEL_CAL, /* accelerometer calibration enforced & missing */
    STAGE_LO_BLK_SWA_LAND,  /* SWA currently on LAND/STEPPED when trying to arm */
    STAGE_LO_BLK_STICK,     /* lift stick not neutral or height knob not low */
    STAGE_LO_BLK_CRASH      /* latched crash until SWD lowered */
};
enum { STAGE_LO_CUE_READY = 1, STAGE_LO_CUE_ARMED = 2, STAGE_LO_CUE_REFUSED = 4 };
struct stage_liftoff {
    uint8_t state, craft_block, swd_block;
    bool swd_safe_seen, ready_announced, post_land_ready, neutral_seen, refuse_latched, crashed;
    uint32_t arm_since_ms, neutral_since_ms;
};
struct stage_link {
    struct stage_perf perf;
    struct stage_flow_cal cal;
    /* Air calibration of the flow (CAL,4..7; stage_flow_cal.h): fed by the
     * estimator in a live step 5 run while airborne; kept after the run until
     * the station clears it. */
    struct stage_flow_air air;
    struct stage_setup setup;
    struct stage_controller control;
    struct stage_estimator estimator;
    struct stage_input input;
    struct stage_request last;
    char cached[STAGE_REPLY_MAX];
    uint16_t cached_size;
    bool session, arm_high, takeover_high, mag_fresh, seen_imu;
    uint32_t imu_good_ms; /* last service pass with a fresh, valid IMU sample */
    int land_cause;       /* reason of a requested landing (15 station, 13 battery), 0 none */
    int32_t ground_measured; /* this run's resting range from the last second before START, mm (0: the stored one) */
    /* Sensor bus error counts seen with the replies of the last ~1.5 s (start check I2C). */
    struct { uint32_t ms, errors; } i2c_seen[16];
    uint8_t i2c_head, i2c_count;
    uint16_t prearm_warn;    /* start checks that only warned this run */
    uint32_t keepalive_ms, rc_ms;
    bool seen_rc, radio_held;
    /* Mode switch (parameter 58): level 0 down = manual (the thrust knob),
     * 1 middle = at most the height stage, 2 up = the selected stage in full
     * (also when there is no switch). target: the stage the station selected;
     * the controller flies the lower of the two (stage_arbitrate()). */
    bool has_switch;
    uint8_t level;
    enum stage_mode target;
    int reason;
    struct stage_store store;
    uint8_t test_motor; /* 1..4 while a MOTOR check runs, else 0 */
    uint32_t test_until;
    /* Controller events since the last FUSE reply (the main loop takes its
     * own copy with stage_take_events for the beeper and the record). */
    uint16_t event_log;
    /* Low-battery judgement of the live run (stage_battery_check). */
    struct stage_battery { float cell_lp; uint32_t last_ms, below_ms; bool have, below, warned; } battery;
    /* v3.5 Step 8 Lift off standalone state. */
    bool standalone;
    struct stage_liftoff liftoff;
};
struct stage_context { bool busy, power_ok, kill_active, motor_output; struct rate_pid_gains rate[3];
                       const int32_t *peripheral; /* STAGE_PERI_VALUES for PERI, else null */
                       /* Infrastructure commands (ACAL, MCAL, FREC) handled by the motor task.
                        * locked indicates active flight, bench or motor output forbids changes.
                        * Returns the status; fills up to 20 values. Null: refused. */
                       unsigned (*infra)(const struct stage_request *r, bool locked, int32_t *v,
                                         unsigned *n, int *failure);
                       /* START: {sequence, bytes} of an unexported record in the way of a
                        * live run, null when there is none (or no recorder). */
                       const int32_t *record_block;
                       /* Start checks: platform refusal (STAGE_RESET_UNCONFIRMED,
                        * STAGE_CLOCK_FAULT; 0 none); accelerometer calibration stored and
                        * gyro bias taken (1 yes, -1 no, 0 unknown: not checked); and
                        * cumulative sensor bus error count since power-on. */
                       uint8_t start_block; int8_t accel_calibrated, gyro_bias_ok;
                       bool have_i2c; uint32_t i2c_errors; };
void stage_link_init(struct stage_link *link);
bool stage_read(struct stage_reader *r, uint8_t byte, uint32_t now, struct stage_request *out);
unsigned stage_reply(struct stage_link *l, const struct stage_request *req,
                     const struct stage_context *ctx, uint32_t now, char *reply, bool *stop_all);
void stage_radio(struct stage_link *l, const uint16_t channels[8], bool valid);
void stage_radio_frame(struct stage_link *l,const uint16_t channels[8],bool valid,
                       bool receiver_failsafe,uint32_t frame_ms,uint32_t now);
/* valid: a fresh, valid receiver frame (rc_fresh). Without one the last
 * command is held for RC_LOSS_MS (radio_held) unless the receiver reports
 * its failsafe (receiver_failsafe): then the loss is immediate. */
/* The stage actually flown: the station's choice capped by the mode switch. */
enum stage_mode stage_wanted(const struct stage_link *l);
/* Brings the controller to stage_wanted() (bumpless; retried while a level
 * cannot be entered yet). Called by stage_service() and on MODE. */
void stage_arbitrate(struct stage_link *l, const struct stage_input *in);
/* battery_low: the low-battery judgement (stage_battery_check) asks for a
 * landing; an airborne height stage then lands. Power measurement faults no
 * longer stop a flight (they still block a start). */
void stage_service(struct stage_link *l, uint32_t now, bool battery_low, bool fresh_sample);
/* Low battery protection: input.cell_v (V per cell, 0 unknown) is low-passed
 * with BATTERY_FILTER_MS so transient thrust sag does not trip it. During
 * TAKEOFF_GRACE_MS after lift-off the filter holds its value. Below
 * BATTERY_LAND_CELL for BATTERY_LAND_MS triggers STAGE_BATTERY_LAND; below
 * BATTERY_WARN_CELL latches STAGE_BATTERY_WARN and emits STAGE_EV_BATTERY_WARN
 * once. Live runs only; call every loop. */
enum { STAGE_BATTERY_LAND = 1, STAGE_BATTERY_WARN = 2 };
unsigned stage_battery_check(struct stage_link *l, uint32_t now);
/* STOP from the station: below STOP_CUT_HEIGHT it ends the run at once at
 * every level (returns true). Higher (or height invalid) it lands an
 * airborne height stage (returns false), refuses while the manual level flies
 * with motors running (returns false: the knob and the power switch are the
 * pilot's), otherwise ends the run (returns true). */
bool stage_stop(struct stage_link *l);
void stage_disarm(struct stage_link *l, int reason);
void stage_commands(const struct stage_link *l, uint16_t commands[4]);
/* Takes and clears the controller's STAGE_EV_* bits (beeper, event rows). */
uint16_t stage_take_events(struct stage_link *l);
/* v3.5 Step 8 Lift off: SWA level (0 down, 1 mid, 2 up) -> flight mode. */
enum stage_mode stage_liftoff_swa_mode(uint8_t level);
/* v3.5 Step 8 Lift off standalone supervisor: call every control cycle before
 * stage_service(). Returns one-shot STAGE_LO_CUE_* bits for on-board buzzer. */
uint8_t stage_liftoff_tick(struct stage_link *l, const struct stage_context *ctx, uint32_t now);
#endif
