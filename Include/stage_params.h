#ifndef STAGE_PARAMS_H
#define STAGE_PARAMS_H
/* Flight parameters: thresholds, limits and timings for the flight stages
 * beyond the rate PID gains and per-stage TUNE groups. Values are integers
 * in the unit named on each line.
 *
 * Ids are append-only: never renumber or reuse one. A settings record stores
 * up to STAGE_PARAM_SLOTS values with the count written at that time, so a
 * record from an older firmware loads and newer ids take their defaults. */
#include <stdbool.h>
#include <stdint.h>

/*  id   name                 default   min     max      unit */
#define STAGE_PARAMS(X) \
    X( 0, STICK_DEADZONE,        60,      0,    250)  /* permille of stick travel, all sticks */ \
    X( 1, ANGLE_RATE_MAX,       650,    200,   1000)  /* mrad/s: level loop output limit */ \
    X( 2, MOTOR_IDLE,            40,     20,    150)  /* permille: lowest command while powered */ \
    X( 3, COLLECTIVE_MAX,       900,    600,    950)  /* permille: room left for attitude */ \
    X( 4, IMU_GRACE_MS,         100,     28,    250)  /* ms: last output held across an IMU gap */ \
    X( 5, RATE_D_FILTER_HZ,      15,      5,     80)  /* Hz: rate D low-pass (bench and flight) */ \
    X( 6, RATE_OUTPUT_LIMIT,    250,    100,    500)  /* permille: rate PID output limit */ \
    X( 7, RATE_I_LIMIT,         150,      0,    400)  /* permille: rate PID integral limit */ \
    X( 8, HOP_START_KNOB,        50,      0,    200)  /* permille of the thrust knob's travel: live starts only below */ \
    X( 9, HEIGHT_START_KNOB,     30,      0,    200)  /* permille: height stages start only below */ \
    X(10, TAKEOFF_CLEARANCE,    150,     50,    600)  /* mm above the resting height */ \
    X(11, TAKEOFF_SPEED,        250,    100,    800)  /* mm/s: assured climb to the clearance */ \
    X(12, SPOOL_MS,             600,    100,   3000)  /* ms: idle to full command at take-off */ \
    X(13, CLIMB_I_LIMIT,        180,     20,    400)  /* permille of thrust: climb integral bound */ \
    X(14, HEIGHT_THRUST_MIN,     20,     20,    300)  /* permille: height loop thrust floor (at least MOTOR_IDLE) */ \
    X(15, HEIGHT_THRUST_MAX,    880,    300,    950)  /* permille: height loop thrust ceiling */ \
    X(16, TILT_COMP_FLOOR,      750,    500,   1000)  /* permille: cos(tilt) floor of the compensation */ \
    X(17, HOLD_CAPTURE,          60,     10,    300)  /* mm/s: height captured below this speed */ \
    X(18, KNOB_FULL,           2000,    300,   5000)  /* mm: knob top = this above the ground, inside the 6 m ToF range */ \
    X(19, KNOB_STEP,             50,     10,    500)  /* mm: knob change that takes over */ \
    X(20, TOUCH_HEIGHT,          35,     10,    100)  /* mm from the resting height */ \
    X(21, TOUCH_CLIMB,           45,     10,    200)  /* mm/s */ \
    X(22, TOUCH_RATE,           350,     50,    600)  /* mrad/s roll/pitch (~20 deg/s, matching PX4 LNDMC_ROT_MAX) */ \
    X(23, TOUCH_MS,            1200,    200,   5000)  /* ms of contact before the motors stop */ \
    X(24, CORRECTION_TILT,       87,      0,    300)  /* mrad: right stick without a position loop (height stage) or nudging a position hold */ \
    X(25, GROUND_GAP_MS,       1000,      0,   3000)  /* ms: range below 2 cm bridged as ground */ \
    X(26, GROUND_LOW,            20,      5,     60)  /* mm: last valid height counting as ground */ \
    X(27, RESTING_HEIGHT,        60,     20,    200)  /* mm above ground still counted as resting */ \
    X(28, NEAR_GROUND,          100,     40,    300)  /* mm: flow may be absent below this */ \
    X(29, RESUME_MS,            300,    100,   5000)  /* ms of good sensor data before resuming */ \
    X(30, WIND_LIMIT,           250,      0,   1000)  /* permille of the tilt limit */ \
    X(31, FLOW_FILTER_MS,         0,      0,    200)  /* ms: flow velocity low-pass, 0 = off; with the accelerometer the flow correction time constant of the fused velocity (0 = flow taken as it is, accelerometer between frames) */ \
    X(32, HEADING_CAPTURE,       80,     20,    500)  /* mrad/s: heading locked below this rate */ \
    X(33, RC_RECOVER_MS,       1000,      0,   5000)  /* ms of receiver back before control returns, 0 = never */ \
    X(34, RC_DESCENT,           220,     80,    600)  /* mm/s: receiver-loss descent */ \
    X(35, RC_SLOW,               80,     30,    300)  /* mm/s: its last part */ \
    X(36, RC_SLOW_HEIGHT,       300,    100,   1000)  /* mm: where the slow part starts */ \
    X(37, RC_HOLD_MS,           200,      0,   2000)  /* ms: thrust held without height */ \
    X(38, RC_RAMP_MS,          1500,    300,   5000)  /* ms: then ramped to zero */ \
    X(39, BATTERY_LAND_CELL,   3000,      0,   3700)  /* mV per cell: automatic landing, 0 = off */ \
    X(40, BATTERY_LAND_MS,     1000,    200,   5000)  /* ms below that before landing */ \
    X(41, BATTERY_WARN_CELL,   3500,      0,   4000)  /* mV per cell: station warning, 0 = off */ \
    X(42, CLIMB_FILTER_MS,      120,     20,    500)  /* ms: range climb-rate filter (round-1 estimator only, without an accelerometer) */ \
    X(43, BARO_WEIGHT,          150,      0,    500)  /* permille: reserved barometer weight slot (superseded by vertical fusion) */ \
    X(44, BARO_MIN_HEIGHT,      250,      0,   3000)  /* mm: barometer used above (rotor wash below; with the range bad it is used at any height) */ \
    X(45, BARO_WINDOW,          350,     50,   1000)  /* mm/s: reserved barometer window slot (superseded by vertical fusion) */ \
    X(46, VERTICAL_COS_MIN,     850,    700,    990)  /* permille: range ignored beyond this tilt */ \
    X(47, FLOW_QUALITY_MIN,      10,      0,    255)  /* raw MTF quality byte floor */ \
    X(48, BRAKE_LOCK_MS,       1000,    200,   5000)  /* ms after the plan reached zero: lock even if still drifting */ \
    X(49, FLOW_DELAY_MS,         20,      0,     80)  /* ms: flow exposure before its arrival (gyro window shift) */ \
    X(50, RNG_GLITCH_MM,        150,     30,   1000)  /* mm: range jump from prediction treated as a glitch */ \
    X(51, RNG_GLITCH_N,           3,      1,     10)  /* frames: same new level this often = terrain step */ \
    X(52, CRASH_TILT,          1000,    500,   1500)  /* mrad: tilt beyond this ... */ \
    X(53, CRASH_MS,             500,    100,   3000)  /* ms: ... for this long while powered = tipped over, motors stop */ \
    X(54, FLOW_QUALITY_RESUME,   35,      0,    255)  /* raw quality: flow valid again only above this (hysteresis) */ \
    X(55, FLOW_RIGHT_SCALE,    1000,    700,   1300)  /* permille: right-axis flow scale relative to forward */ \
    X(56, HEIGHT_KNOB_CH,         5,      0,      8)  /* receiver channel of the height knob (left, VRA), 0 = none */ \
    X(57, HEIGHT_KNOB_REVERSE,    0,      0,      1)  /* 1 = height knob reversed */ \
    X(58, MODE_SWITCH_CH,         7,      0,      8)  /* SWA, steps 5-7: up = the step, each notch down one level less; 0 = none */ \
    X(59, MODE_SWITCH_REVERSE,    0,      0,      1)  /* 1 = mode switch reversed */ \
    X(60, KNOB_THRUST_MAX,      900,    200,    950)  /* permille: step 4 thrust at the knob top; knob -100..+100 = 0..this */ \
    X(61, STOP_CUT_HEIGHT,     1000,    100,   3000)  /* mm above the resting height: station STOP cuts at once below (or without a valid height) */ \
    X(62, SWA_SINK,              40,      0,    200)  /* permille: SWA middle of step 5 without height: hover estimate minus this */ \
    X(63, STEP_REPEAT_MS,       300,    100,   2000)  /* ms: stepped thrust, lift stick held down repeats a step down */ \
    X(64, STEP_THRUST,           30,      5,    100)  /* permille: stepped thrust (SWA down in step 5, range lost): one step */ \
    X(65, STEP_ZONE,            500,    200,    900)  /* permille of lift-stick travel that counts as a step */ \
    X(66, SWA_DESCENT,          500,    100,   1000)  /* mm/s: SWA middle of step 5, descent to the ground (slowed near it) */ \
    /* Vertical and horizontal complementary filter time constants (slots 42,  \
     * 43 and 45 remain reserved for compatibility; 31 FLOW_FILTER_MS sets the \
     * flow correction weight in horizontal fusion). */                         \
    X(67, FUSE_RANGE_TC,        300,    100,   3000)  /* ms: range pulls height and climb in with this time constant (smaller = trust range more) */ \
    X(68, FUSE_BARO_TC,        2000,    300,  20000)  /* ms: the same for the barometer when it is the height source (range bad or absent > 0.2 s) */ \
    X(69, FUSE_BIAS_TC,        5000,   1000,  30000)  /* ms: accelerometer bias learning, vertical and horizontal (at least the source's time constant) */ \
    X(70, FUSE_OFFSET_TC,     10000,   1000,  30000)  /* ms: barometer offset follows range height this slowly (pressure drift, gentle terrain) */ \
    /* Fault judgement: every fault needs its confirm time to be declared and  \
     * a clean stretch to be cleared. */                                       \
    X(71, HEIGHT_BAD_MS,       1000,    200,   5000)  /* ms: range or barometer missing/invalid this long = bad; shorter gaps are bridged by the accelerometer */ \
    X(72, RANGE_GOOD_MS,       2000,    200,  10000)  /* ms: range valid and self-consistent this long = good again (height re-anchored, target shifted) */ \
    X(73, RANGE_FAULT_MS,      1500,    300,  10000)  /* ms: range stuck, or its innovation beyond RANGE_DISAGREE_MM, this long = bad */ \
    X(74, RANGE_STUCK_MM,       300,    100,   2000)  /* mm: with a climb commanded (beyond HOLD_CAPTURE) for RANGE_FAULT_MS, inertial height moved this far while range moved < 1/10 of it = stuck */ \
    X(75, RANGE_DISAGREE_MM,    400,    100,   3000)  /* mm: range innovation counted as disagreeing (not a terrain step) */ \
    X(76, BARO_GOOD_MS,        3000,    500,  15000)  /* ms: barometer valid this long = good again; also its disagreement confirm (recovery from it: 5/3 of this) */ \
    X(77, BARO_DISAGREE_MM,    1500,    300,   5000)  /* mm: barometer innovation (against range height + offset) counted as disagreeing */ \
    X(78, FLOW_BAD_MS,          500,    100,   3000)  /* ms: flow lost this long = bad (height hold); shorter gaps are bridged by the accelerometer */ \
    X(79, FLOW_GOOD_MS,        1000,      0,   5000)  /* ms: flow valid (quality above FLOW_QUALITY_RESUME) this long = good again */ \
    X(80, MAG_TC,             10000,      0,  30000)  /* ms: magnetometer corrects the gyro heading drift this slowly, 0 = off */ \
    X(81, MAG_FIELD_TOL,        150,     50,    500)  /* permille: field strength this far from the reference = interference, magnetometer ignored */ \
    X(82, HOVER_LEARN_TC,     10000,      0,  30000)  /* ms: hover thrust learns from the climb integral this slowly (steady hold only, +-25 % per run), 0 = off */ \
    X(83, LAND_THRUST,          750,    300,    950)  /* permille of the hover feedforward: range-free touchdown needs thrust below this, no sink and stillness */ \
    X(84, CRASH_ERR_MS,        2000,      0,  10000)  /* ms: attitude 30 deg off its target this long while powered = crashed, motors stop; 0 = off */ \
    /* 85..92: flight recorder, calibration and link parameters. */ \
    X(85, REC_MINUTES,           15,      1,     60)  /* min: longest record a live run is planned for; the flight-record space this many minutes take (140 rows/s, 3.92 kB/s) must hold no unexported record, else START is refused with reason 18 */ \
    X(86, CAL_STILL_MS,        1500,    500,   5000)  /* ms: ACAL, held still this long before a pose is taken */ \
    X(87, CAL_STILL_RATE,        52,     10,    200)  /* mrad/s: ACAL, every gyro axis below this counts as still (52 = 3 deg/s) */ \
    X(88, CAL_STILL_ACCEL,       15,      2,    200)  /* mg: ACAL, accelerometer standard deviation over the still time below this */ \
    X(89, ACAL_RESIDUAL,         20,      2,    200)  /* mg RMS: ACAL fit residual above this is refused (needs a 7th pose to mean anything) */ \
    X(90, MCAL_RESIDUAL,         60,     10,    300)  /* permille of the field RMS: MCAL fit residual above this is refused */ \
    X(91, MCAL_SPAN,            600,    200,   1000)  /* permille of the field diameter every axis must have been turned through for MCAL */ \
    X(92, LINK_BAUD,             96,     96,   1152)  /* 100 baud: USART1 (HC-05) rate the board found and uses (read-only for the station; set by the board, see service_link_baud and hc05_setup) */ \
    X(93, DIODE_DROP_MV,        450,      0,   1000)  /* mV: drop of the reverse-protection diode D1, added to the measured voltage when a battery pack is present */ \
    /* 94..95: climb-rate target smoothing (ArduPilot PILOT_ACCEL_Z). */ \
    X(94, CLIMB_ACCEL_UP,      1000,    100,   5000)  /* mm/s^2: the climb-rate target rises at most this fast (stick snap, knob jump, take-off, end of a descent) */ \
    X(95, CLIMB_ACCEL_DOWN,    1000,    100,   5000)  /* mm/s^2: the climb-rate target falls at most this fast (stop of a climb, start of a descent) */ \
    /* 96..: settings v6 (128 slots). */ \
    X(96, MAG_ALIGN_HEIGHT,     500,      0,   3000)  /* mm: magnetometer reference and heading alignment only above this height (avoids floor magnetic distortion); below it the gyro holds heading. 0 = take on ground */ \
    /* 97..: safety checks and fault-handling parameters.                      \
     * From index 100 on the PAR wire id is index + 100 (stage_param_wire_id). */ \
    X(97, CRASH_ACCEL,         3000,    500,  30000)  /* mm/s^2: crash check stops motors only at rest (earth-frame accel below this, 1 Hz LPF); 30000 = disabled */ \
    X(98, TAKEOFF_GRACE_MS,    1000,      0,   5000)  /* ms after lift-off: no crash check and no low-battery judgement during take-off surge */ \
    X(99, HOVER_LEARN_HEIGHT,   300,      0,   3000)  /* mm above resting height: hover thrust learned only above ground-effect zone and without degrade */ \
    X(100, BATTERY_FILTER_MS,  5000,      0,  30000)  /* ms: cell voltage low-pass before low-battery judgement; 0 = unfiltered */ \
    X(101, NOISE_GATE_MULT,       5,      2,     20)  /* times: range and barometer disagreement gates = this x the innovation RMS measured in steady stretches (PX4 EKF2 gates in standard deviations), never below RANGE_DISAGREE_MM / BARO_DISAGREE_MM */ \
    X(102, TUMBLE_RATE,       10000,   5000,  30000)  /* mrad/s: a rate beyond this on any axis counts towards a tumble (below the +-2000 deg/s = 34.9 rad/s full scale, gy86.h); a single sample is only reported */ \
    X(103, TUMBLE_MS,           300,    200,   2000)  /* ms: the rate beyond TUMBLE_RATE this long (300 ms = 75 samples at 250 Hz, at least 50) with the craft upset (tilt beyond CRASH_TILT or specific force off 1 g by CRASH_ACCEL) = tumble, motors stop */ \
    X(104, IMU_REINIT_MS,        20,      5,    200)  /* ms: after failed IMU reads in flight, clear bus and reconfigure IMU (no reset, attitude kept) at this interval while holding output up to IMU_GRACE_MS */ \
    X(105, BATTERY_ARM_CELL,   3670,      0,   4200)  /* mV per cell: live START refused below this resting voltage (reason 19); 0 = not checked */ \
    X(106, RC_LOSS_MS,          500,    100,   1000)  /* ms without a valid receiver frame before receiver-loss failsafe; receiver failsafe flag and SWD act at once */ \
    /* 107..119: flow gating, ground-effect and pre-arm parameters. */ \
    X(107, FLOW_GATE_MMS,       300,    100,   1000)  /* mm/s: flow velocity beyond this from accelerometer prediction is dropped (FLOW_BAD_MS of drops = flow bad) */ \
    X(108, FLOW_DIVERGE_MM,    1500,    300,   5000)  /* mm: locked position beyond this for FLOW_DIVERGE_MS = flow diverging, drop to height hold until SWA down */ \
    X(109, FLOW_DIVERGE_MS,    1000,    200,   5000)  /* ms: a divergence sign held this long (the other sign: beyond 1.5 x the travel speed and still speeding up although the tilt leans against it) */ \
    X(110, FLOW_MAX_HEIGHT,    3000,    500,   5000)  /* mm of range: flow not used beyond this distance; steps 6-7 climb to 0.9 of it at most (PX4 SENS_FLOW_MAXHGT; ArduPilot max(0.7 x 6 m - 1 m, 1 m) = 3.2 m) */ \
    X(111, FLOW_MAX_RATE,      7000,   1000,  20000)  /* mrad/s: a flow rate beyond this is dropped; ground speed targets keep the flow below half of it, 0.5 x this x height (PX4 SENS_FLOW_MAXR; PMW3901-class sensors about 7.4 rad/s) */ \
    X(112, STEP_FLOOR,          500,      0,    900)  /* permille of hover thrust (voltage-compensated): lowest stepped thrust in the air (at least MOTOR_IDLE); motors stop only after touchdown */ \
    X(113, BARO_GE_DZ,          300,      0,   4000)  /* mm: with range bad, deadzone on negative barometer innovations below BARO_MIN_HEIGHT (rotor wash); 0 = off */ \
    X(114, MAG_INC_TOL,         175,     50,   1000)  /* mrad: field inclination deviation from aloft reference treated as interference; strength check MAG_FIELD_TOL stays */ \
    X(115, STEPT_STICK,         150,     60,    500)  /* permille of stick travel: stick deflection pausing/refusing a step test */ \
    X(116, PREARM_ENFORCE,        3,      0,      3)  /* pre-arm checks enforced on live START (reason 20): bit 0 accel calibrated, bit 1 gyro bias ready; 0 = warn only */ \
    X(117, AIRBORNE_HEIGHT,     120,     50,    500)  /* mm above resting height that counts as airborne for mode transitions and landing detection */ \
    X(118, SWITCH_UP_CLIMB,     300,     50,   1000)  /* mm/s: back up from stepped thrust to a height level only climbing or sinking slower than this (was a fixed 0.30 m/s) */ \
    X(119, LAND_CONTACT_MS,    1400,    500,   5000)  /* ms of touchdown in the automatic landing (and the receiver-loss descent) before the run ends (was a fixed 1.4 s) */ \
    X(120, LAND_CUT_THRUST,     220,     50,    600)  /* permille of the hover thrust: the automatic landing ends only with the unloaded thrust below this (was a fixed 22 %) */ \
    X(121, TOUCH_SPEED,          80,     20,    300)  /* mm/s: touchdown needs the ground speed below this while flow is valid (landings, thrust touchdown; was a fixed 0.08 m/s) */ \
    X(122, HOVER_LEARN_RANGE,   250,     50,    500)  /* permille: the hover thrust learned in a run stays within this of its start value (was a fixed +-25 %) */ \
    X(123, HOVER_LEARN_TILT,     87,     17,    262)  /* mrad: hover thrust learned only flying more level than this (was a fixed 5 deg) */ \
    X(124, CONTROL_TRIGGER,       1,      0,      1)  /* 1 = run control immediately when a new IMU sample is published (at least every 2 ms for link); 0 = fixed 2 ms polling */ \
    X(125, ITERM_AIR_THRUST,    600,      0,   1000)  /* permille of hover thrust: hold rate-loop integrals at zero on the ground (below this thrust share or within TOUCH_HEIGHT); 0 = off */ \
    X(126, FLOW_CAL_AIR_RATE,   140,     50,    600)  /* mrad/s: body rate threshold counting as an active rocking window in air flow calibration; yaw > 20 deg/s pauses */ \
    X(127, FLOW_RANGE_OFFSET,     0,    -50,     50)  /* mm added to range distance used to scale optical-flow velocity (flow only; height loops use raw range) */ \
    X(128, HEIGHT_CEILING,     2000,    500,   5000)  /* mm above ground: highest height target commanded by lift stick in steps 5-7 (flow steps also cap at 0.9 * FLOW_MAX_HEIGHT) */ \
    X(129, RELAX_BLEND_MS,      500,    100,   3000)  /* ms: after lift-off, the attitude target returns from the resting attitude to the commanded one over this (v3.3 ground relax; ArduPilot's take-off ramp is of this order) */ \
    X(130, FLOW_YAW_MRAD,         0,   -262,    262)  /* mrad: mounting yaw of the mapped optical-flow axes against the body axes (v3.4, wire id 230; +-262 mrad ~= +-15 deg), measured by the two-height rotation calibration and rotated out in stage_estimate so a slightly skewed sensor does not couple pitch/roll velocity */ \
    X(131, FLOW_CAL_ROT_RATE,   250,     80,    600)  /* mrad/s: minimum per-axis rotation rate counted as active rocking in the two-height hand-held flow calibration (v3.4, wire id 231; 250 mrad/s ~= 14.3 deg/s) */ \
    X(132, FLOW_CAL_YAW_MAX,    450,    150,   1500)  /* mrad/s: maximum yaw rate accepted during two-height hand-held flow calibration before rejecting the window as wrist twist (v3.4, wire id 232; 450 mrad/s ~= 25.8 deg/s) */ \
    X(133, FLOW_CAL_CLIMB_MAX,  350,    100,   1500)  /* mm/s: maximum vertical speed accepted during two-height hand-held flow calibration so raising/lowering between heights is ignored (v3.4, wire id 233) */ \
    X(134, FLOW_CAL_WINDOW,       3,      1,      8)  /* frames: number of ~20 ms flow frames accumulated into one regression window in the hand-held rotation calibration (v3.4, wire id 234) */ \
    X(135, FLOW_CAL_LOW_MM,     750,    300,    900)  /* mm: upper slant-range bound of the low height band in the two-height hand-held flow calibration; must stay at least 150 mm below FLOW_CAL_HIGH_MM (v3.4, wire id 235) */ \
    X(136, FLOW_CAL_HIGH_MM,    950,    800,   2000)  /* mm: lower slant-range bound of the high height band in the two-height hand-held flow calibration; must stay at least 150 mm above FLOW_CAL_LOW_MM (v3.4, wire id 236) */ \
    X(137, FLOW_CAL_CELL_DEG,   540,    270,   1440)  /* deg: target accumulated rocking angle per cell (low/high x pitch/roll) in the two-height flow calibration wizard; same 540 deg baseline as v3.3 (v3.4, wire id 237) */ \
    X(138, FLOW_CAL_TIMEOUT_MIN, 10,      1,     30)  /* minutes: idle/session timeout of the two-height hand-held flow calibration so setting the craft down to rest does not abort early (v3.4, wire id 238) */ \
    X(139, FLOW_LOCK_EXTRA_MS,  500,      0,   1500)  /* ms: extra post-liftoff wait margin added to FLOW_GOOD_MS above NEAR_GROUND before steps 6-7 degrade to height hold for unacquired flow (v3.4, wire id 239) */ \
    X(140, FLOW_CAL_TILT_MAX,   700,    350,   1050)  /* mrad: maximum roll/pitch tilt accepted in the two-height hand-held flow calibration before skipping the window (v3.4, wire id 240; 700 mrad ~= 40.1 deg) */ \
    X(141, FLOW_CAL_SPIN_MAX,  4000,   1500,   8000)  /* mrad/s: maximum roll/pitch angular rate accepted in the two-height hand-held flow calibration before skipping the window (v3.4, wire id 241; 4000 mrad/s ~= 229.2 deg/s) */ \
    X(142, FLOW_GATE_RATE,        0,      0,   1000)  /* mrad/s: angular-rate component of the optical-flow innovation gate, combined in quadrature with FLOW_GATE_MMS as sqrt(base^2 + (rate * d)^2); 0 = fixed FLOW_GATE_MMS (wire id 242) */ \
    X(143, LAND_UNLOAD_RATE,    250,      0,    600)  /* permille/s: active climb-integral unloading rate during Stage-1 GROUND_CONTACT (PX4 two-stage land detector) once commanded descent stalls near the ground for 0.25 s, breaking ground effect on uneven landing spots without risking mid-air motor cut (v3.5, wire id 243); 0 = off */ \
    X(144, MANUAL_FLARE_MAX,    220,     80,    500)  /* mm/s: near-ground descent ceiling when the pilot actively pushes the lift stick down, smoothly decoupled from automatic TUNE.LAND.FLARE so manual landing cuts through 7-inch ground effect while auto-land and knob-to-ground stay soft (v3.5, wire id 244) */ \
    X(145, VEL_XY_D,              0,      0,    150)  /* mrad/(m/s^2): low-pass (5 Hz) derivative damping on fused horizontal velocity in->vx/vy (PX4 MPC_XY_VEL_D_ACC; never raw accel_ne) to damp velocity-loop overshoot when raising velocity P after FLOW_FILTER_MS is enabled (v3.5, wire id 245); 0 = off */ \
    X(146, POS_TRACK_MODE,        0,      0,      1)  /* v3.5 F4 (wire id 246): 1 = continuous position-target closed loop during translation and braking (integrating plan_vx/vy with a 0.40 m leash, ArduPilot/PX4 style); 0 = default legacy v3.4 velocity-only brake then lock after stop */ \
    X(147, LIFTOFF_MODE,          0,      0,      1)  /* Standalone Lift off mode (wire id 247): 0 = stepped flight stages; 1 = standalone boot pre-arm + SWD high arming */ \
    X(148, LIFTOFF_SWA_UP,        0,      0,      5)  /* v3.5 Lift off SWA up mode (wire id 248): 0=MOVE, 1=YAW, 2=HOLD, 3=HEIGHT, 4=LAND, 5=STEPPED */ \
    X(149, LIFTOFF_SWA_MID,       3,      0,      5)  /* v3.5 Lift off SWA middle mode (wire id 249): default 3=HEIGHT */ \
    X(150, LIFTOFF_SWA_DOWN,      4,      0,      5)  /* v3.5 Lift off SWA down mode (wire id 250): default 4=LAND */ \
    X(151, LIFTOFF_HEIGHT_KNOB,   1,      0,      1)  /* v3.5 Lift off height knob enable (wire id 251): 1 = height knob active ground..KNOB_FULL (default, same as steps 5-7); 0 = lift stick only */ \
    X(152, LIFTOFF_RING_OVERWRITE,1,      0,      1)  /* v3.5 Lift off recorder ring overwrite (wire id 252): 1 = overwrite oldest record without blocking arming when unexported records exist; 0 = enforce unexported protection */ \
    X(153, LIFTOFF_ARM_MS,      500,    200,   2000)  /* ms: hold time with SWD high, pre-arm checks passed and sticks neutral before Lift off arms (v3.5, wire id 253) */ \
    X(154, LIFTOFF_BEEP,          1,      0,      1)  /* v3.5 Lift off on-board buzzer cues (wire id 254): 1 = ready/armed/refused tones (still gated by board mute switch SW5); 0 = silent */ \
    X(155, LIFTOFF_STATUS_LED,    1,      0,      1)  /* v3.5 Lift off top-right dual status LEDs (wire id 255): 1 = RGB7 craft pre-arm status + RGB8 SWD switch status (both green to fly; motor LEDs RGB2-5 unchanged, RGB1/6 dark); 0 = off */

#define STAGE_PARAM_ENUM(id, name, def, lo, hi) PARAM_##name = id,
enum stage_param_id { STAGE_PARAMS(STAGE_PARAM_ENUM) STAGE_PARAM_COUNT };
#undef STAGE_PARAM_ENUM
/* Room reserved in the settings record (v4: two flash pages); ids beyond the
 * count read defaults. v3 records held 64. */
/* Slots per settings version: v3 64, v4/v5 96, v6 128, v7 160, v8 256. */
enum { STAGE_PARAM_SLOTS = 256, STAGE_PARAM_SLOTS_V7 = 160, STAGE_PARAM_SLOTS_V6 = 128, STAGE_PARAM_SLOTS_V4 = 96, STAGE_PARAM_SLOTS_V3 = 64 }; /* v3.5: 256 slots (settings v8, nearest 2^n) */
_Static_assert((int)STAGE_PARAM_COUNT <= (int)STAGE_PARAM_SLOTS, "parameter slots full");

/* PAR wire ids. Flight parameters 0..99 travel as their own index; ids
 * 100..132 are the TUNE/WIND/HOVER/GROUND aliases (stage_link.h), so flight
 * parameters from index 100 on travel as index + 100 (200..239). PARS
 * batches and the settings record use the plain index. */
enum { STAGE_PARAM_WIRE_SPLIT = 100, STAGE_PARAM_WIRE_HIGH = 200 };
static inline unsigned stage_param_wire_id(unsigned index)
{
    return index < STAGE_PARAM_WIRE_SPLIT ? index : index - STAGE_PARAM_WIRE_SPLIT + STAGE_PARAM_WIRE_HIGH;
}
/* Index of a flight parameter from its wire id; -1 for any other id. */
static inline int stage_param_from_wire(unsigned wire)
{
    if (wire < STAGE_PARAM_WIRE_SPLIT) return wire < (unsigned)STAGE_PARAM_COUNT ? (int)wire : -1;
    if (wire < STAGE_PARAM_WIRE_HIGH) return -1;
    const unsigned index = wire - STAGE_PARAM_WIRE_HIGH + STAGE_PARAM_WIRE_SPLIT;
    return index < (unsigned)STAGE_PARAM_COUNT ? (int)index : -1;
}

struct stage_param_info { int16_t def, min, max; };
extern const struct stage_param_info stage_param_info[STAGE_PARAM_COUNT];
/* Live values, owned by the motor task (settings load and the PAR op). */
extern int16_t g_stage_param[STAGE_PARAM_COUNT];

static inline int32_t stage_param(enum stage_param_id id) { return g_stage_param[id]; }
bool stage_param_valid(unsigned id, int32_t value);
/* Writes one value if valid; applies side effects (rate PID filters). */
bool stage_param_set(unsigned id, int32_t value);
void stage_params_defaults(void);
/* Pushes the values other modules keep (rate PID filter and limits). */
void stage_params_apply(void);
#endif
