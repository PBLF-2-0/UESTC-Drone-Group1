#include "stage_control.h"
#include "stage_math.h"
#include "flow_quality.h"
#include "imu_rate.h"
#include "stage_params.h"
#include "stage_flow_cal.h"

/* MicoAir MTF-02P specifies 8 cm minimum working distance for optical flow.
 * Its independent time-of-flight rangefinder remains useful below this. */
#define FLOW_MIN_DISTANCE_M .08f
#define RANGE_MIN_DISTANCE_M (STAGE_RANGE_MIN_MM / 1000.f)
#define RANGE_MAX_DISTANCE_M 6.f
#define GRAVITY 9.80665f
/* Height faults affecting altitude hold: step 5 relies primarily on the range
 * sensor (barometer acts as a cross-check notice); steps 6-7 keep the degrade
 * chain and can hold altitude on either sensor while the other is faulted. */
static uint8_t height_faults(enum stage_mode target)
{
    return target == STAGE_HEIGHT ? (uint8_t)STAGE_FH_RANGE_BAD : (uint8_t)(STAGE_FH_RANGE_BAD | STAGE_FH_BARO_BAD);
}

/* All velocities use metres/second. Local coordinates are level, not tied to
 * geographic north. The yaw supplied by the attitude estimator defines them. */
static float bounded(float x, float low, float high)
{
    if (x < low) return low;
    if (x > high) return high;
    return x;
}

static bool within(float x, float low, float high) { return x >= low && x <= high; }
static float larger(float a, float b) { return a > b ? a : b; }

/* Flight ladder after the hop: height (take-off, hold, landing to the ground),
 * position hold, turn in place, then translation. Every flow stage keeps the
 * ground position whenever the translation sticks are released (brake, then
 * lock), so no stage can leave the craft drifting. The BRAKE id remains a
 * protocol alias of MOVE; LAND remains the automatic descent used directly. */
static bool flow_mode(enum stage_mode m) { return m >= STAGE_MOVE; }
static bool moves(enum stage_mode m) { return m == STAGE_MOVE || m == STAGE_BRAKE; }
/* No stick turns the craft at the manual level (step 4 / mode switch down). */
static bool yaw_stick(enum stage_mode m) { return m == STAGE_YAW || moves(m); }

/* Flight parameter (stage_params.h) in SI units: millimetres, milliseconds,
 * permille and milliradians all scale by 0.001. */
static float par(enum stage_param_id id) { return .001f * (float)stage_param(id); }

struct knob { uint16_t initial, minimum, maximum; };
static const struct knob knobs[7][4] = {
    /* Hop (step 4): level gain; tilt limit of the position loops (steps 6-7);
     * right-stick drift correction at full stick (52 mrad ~= 3 deg). */
    {{3000,500,6000}, {260,50,400}, {52,10,87}},
    {{450,50,800}, {1200,200,3000}, {240,20,600}, {220,0,500}}, /* climb, height P, speed PI */
    {{600,50,1200}, {200,25,500}, {800,200,3000}, {3000,500,20000}}, /* travel speed, velocity P, accel, jerk */
    /* Stop speed 120 mm/s: stays above resting optical-flow noise (~+-0.1 m/s)
     * so the 200 ms braking dwell completes reliably without restarting. */
    {{200,25,500}, {120,20,200}, {200,100,1000}, {1000,200,3000}},    /* braking P, stop speed, dwell, braking decel */
    {{800,100,2000}, {450,50,800}},                            /* position P, recovery speed */
    {{700,100,1000}, {2000,250,4000}},                         /* yaw speed, heading P */
    {{220,50,500}, {80,20,200}, {300,100,600}}                 /* descent, flare speed, clearance */
};
/* Entries a group had in v3: a stored group read back from v3 keeps the
 * later entries at their defaults (written groups are always complete). */
static const uint8_t v3_counts[7] = {2,4,2,3,2,2,3};
static unsigned knob_count(unsigned mode)
{
    static const uint8_t counts[7] = {3,4,4,4,2,2,3};
    return mode >= STAGE_MANUAL && mode <= STAGE_LAND ? counts[mode-STAGE_MANUAL] : 0;
}
static uint16_t knob_value(const struct stage_tuning *t, unsigned mode, unsigned index)
{
    const unsigned group = mode-STAGE_MANUAL;
    /* A zero group is all defaults. Entries added in v3.1 (acceleration,
     * jerk, braking deceleration) read as their default while zero, so a
     * group stored before them keeps working. */
    if (!t->value[group][0] || (index >= v3_counts[group] && !t->value[group][index]))
        return knobs[group][index].initial;
    return t->value[group][index];
}
unsigned stage_tune_read(const struct stage_tuning *t, unsigned mode, int32_t out[4])
{
    const unsigned count=knob_count(mode);
    for (unsigned i=0;i<count;i++) out[i]=knob_value(t,mode,i);
    return count;
}
static bool valid_tuning(unsigned mode, const int32_t *values, unsigned n)
{
    if (!n || n!=knob_count(mode)) return false;
    const unsigned group=mode-STAGE_MANUAL;
    for (unsigned i=0;i<n;i++) {
        const struct knob *k=&knobs[group][i];
        if (values[i]<k->minimum || values[i]>k->maximum) return false;
    }
    if (mode==STAGE_LAND && values[1]>values[0]) return false;
    return true;
}
bool stage_tune_info(unsigned mode, unsigned index, int32_t out[3])
{
    if (index >= knob_count(mode)) return false;
    const struct knob *k = &knobs[mode-STAGE_MANUAL][index];
    out[0] = k->initial; out[1] = k->minimum; out[2] = k->maximum;
    return true;
}
bool stage_tune_write(struct stage_tuning *t, unsigned mode, const int32_t *values, unsigned n)
{
    if (!valid_tuning(mode,values,n)) return false;
    for (unsigned i=0;i<n;i++) t->value[mode-STAGE_MANUAL][i]=(uint16_t)values[i];
    return true;
}
bool stage_tuning_valid(const struct stage_tuning *t)
{
    if (t->wind_gain > STAGE_WIND_GAIN_MAX) return false;
    for (unsigned mode=STAGE_MANUAL;mode<=STAGE_LAND;mode++) {
        const unsigned group=mode-STAGE_MANUAL;
        if (!t->value[group][0]) {
            for (unsigned i=1;i<4u;i++) if (t->value[group][i]) return false;
            continue;
        }
        int32_t values[4];
        const unsigned n=stage_tune_read(t,mode,values);
        for (unsigned i=n;i<4u;i++) if (t->value[group][i]) return false;
        if (!valid_tuning(mode,values,n)) return false;
    }
    return true;
}
static float setting(const struct stage_controller *c, unsigned mode, unsigned index)
{
    return .001f * knob_value(&c->cfg.tuning,mode,index);
}

/* Highest height above the ground (sensor height) the stick may climb to:
 * HEIGHT_CEILING (parameter 128, v3.3; was the knob's full scale KNOB_FULL), and in the flow steps (6-7, also while
 * degraded) 0.9 of FLOW_MAX_HEIGHT, so flow is not lost at the top (PX4
 * limits the height while relying on flow to SENS_FLOW_MAXHGT; the 10 %
 * margin keeps the height hold's overshoot inside it). */
static float ceiling(const struct stage_controller *c)
{
    const float top = c->cfg.ground_height + par(PARAM_HEIGHT_CEILING); /* v3.3: its own parameter */
    if (flow_mode(c->target) && c->target != STAGE_LAND) {
        const float flow_top = .9f * par(PARAM_FLOW_MAX_HEIGHT);
        return flow_top < top ? flow_top : top;
    }
    return top;
}

/* Ground speed the flow can still measure at this height: PX4 keeps the
 * flow rate below half of SENS_FLOW_MAXR (FLOW_MAX_RATE), 0.5 x rate x
 * height. A limit on the speed targets, not a loop. */
static float flow_speed_limit(const struct stage_input *in)
{
    const float h = in->height > FLOW_MIN_DISTANCE_M ? in->height : FLOW_MIN_DISTANCE_M;
    return .5f * par(PARAM_FLOW_MAX_RATE) * h;
}

static float stick(float x)
{
    const float deadzone = par(PARAM_STICK_DEADZONE);
    if (x > deadzone) return (x - deadzone) / (1.f - deadzone);
    if (x < -deadzone) return (x + deadzone) / (1.f - deadzone);
    return 0;
}

static float short_angle(float a)
{
    if (a > 3.14159265f) return a - 6.28318531f;
    if (a < -3.14159265f) return a + 6.28318531f;
    return a;
}

static void limit_vector(float *x, float *y, float maximum)
{
    const float length2 = *x * *x + *y * *y;
    if (length2 > maximum * maximum) {
        const float scale = maximum / stage_sqrt(length2);
        *x *= scale;
        *y *= scale;
    }
}

/* A sample the IMU can have produced at all: angles within a turn, rates
 * within the +-2000 deg/s (34.9 rad/s) full scale (gy86.h). A high rate is
 * no longer an invalid sample: the tumble check in run() needs it to last
 * (TUMBLE_MS) and the craft to be upset, so one glitch cannot stop the motors
 * in the air. */
static bool imu_valid(const struct stage_input *in)
{
    if (!in->imu_ok) return false;
    for (unsigned i = 0; i < 3u; ++i)
        if (!within(in->angle[i], -3.142f, 3.142f) || !within(in->rate[i], -40.f, 40.f))
            return false;
    return true;
}

const uint16_t stage_gain_limits[3][2] = {{1,12000}, {0,10000}, {0,2000}};

unsigned stage_rate_gain_errors(const struct rate_pid_gains rate[3])
{
    unsigned errors=0;
    for (unsigned axis=0; axis<3; ++axis) {
        if (!within(rate[axis].kp, stage_gain_limits[0][0]*.001f, stage_gain_limits[0][1]*.001f)) errors |= 1u << (3u*axis);
        if (!within(rate[axis].ki, stage_gain_limits[1][0]*.001f, stage_gain_limits[1][1]*.001f)) errors |= 2u << (3u*axis);
        if (!within(rate[axis].kd, stage_gain_limits[2][0]*.001f, stage_gain_limits[2][1]*.001f)) errors |= 4u << (3u*axis);
    }
    return errors;
}

static enum stage_result ready(enum stage_mode mode, const struct stage_config *cfg,
                               const struct stage_input *in)
{
    if (mode < STAGE_MANUAL || mode > STAGE_LAND) return STAGE_BAD_MODE;
    if (!imu_valid(in)) return STAGE_BAD_IMU;
    if (!in->rc_ok || !within(in->right, -1, 1) || !within(in->forward, -1, 1) ||
        !within(in->yaw, -1, 1) || !within(in->throttle, 0, 1) || !within(in->lift, -1, 1) ||
        !within(in->height_knob, 0, 1)) return STAGE_BAD_RC;
    if (stage_rate_gain_errors(cfg->rate)) return STAGE_BAD_CONFIG;
    if (mode >= STAGE_HEIGHT) {
        if (!within(cfg->hover, .05f, .8f)) return STAGE_BAD_CONFIG;
        if (!in->height_ok || !within(in->height, 0.f, RANGE_MAX_DISTANCE_M) ||
            !within(in->climb, -5.f, 5.f)) return STAGE_BAD_HEIGHT;
    }
    if (mode >= STAGE_MOVE && (!in->xy_ok || !within(in->x, -1000.f, 1000.f) ||
        !within(in->y, -1000.f, 1000.f) || !within(in->vx, -5.f, 5.f) ||
        !within(in->vy, -5.f, 5.f))) return STAGE_BAD_FLOW;
    if (mode == STAGE_LAND && !within(cfg->ground_height, RANGE_MIN_DISTANCE_M, .5f))
        return STAGE_BAD_CONFIG;
    return STAGE_OK;
}

bool stage_land(struct stage_controller *c)
{
    /* The hop and the pilot's stepped thrust cannot land by themselves; a
     * height stage that fell back to stepped thrust latches the landing (no
     * step up) until its height returns. */
    if (!c->active || c->preview || c->on_ground || c->knob_thrust || c->pilot_manual ||
        c->output.collective <= 0.f) return false;
    c->land_request = true;
    c->takeoff = false;
    c->knob_caught = false;
    return true;
}

/* A running step test that drives the loops (not paused by the pilot). */
static bool steptest_driving(const struct stage_controller *c)
{
    return stage_steptest_running(c) && !c->steptest.paused;
}

void stage_steptest_abort(struct stage_controller *c, enum stage_steptest_code why)
{
    struct stage_steptest *t = &c->steptest;
    if (!stage_steptest_running(c)) return;
    /* Bumpless hand-back: the height is captured again once slow, the
     * position braked and locked where the craft is. */
    if (t->kind <= 2u) c->height_hold = false;
    else c->holding = c->braking = c->planned = false;
    t->phase = 0;
    t->paused = false;
    t->abort_reason = (uint8_t)why;
    c->events |= STAGE_EV_STEPTEST;
}

void stage_end(struct stage_controller *c, enum stage_result reason)
{
    stage_steptest_abort(c, STAGE_ST_ENDED);
    c->active = false;
    c->wind_x = c->wind_y = 0;
    c->reason = reason;
    c->output = (struct stage_output){0};
}

uint16_t stage_control_take_events(struct stage_controller *c)
{
    const uint16_t e = c->events;
    c->events = 0;
    return e;
}

/* Battery compensation of the hover thrust: thrust follows (voltage x
 * command), so the same lift at a lower cell voltage needs REF/V more. */
static float hover_comp(const struct stage_controller *c)
{
    return c->cell_v_lp > 0.f ? bounded(STAGE_HOVER_CELL_REF / c->cell_v_lp, .85f, 1.2f) : 1.f;
}
static float hover_now(const struct stage_controller *c) { return c->cfg.hover * hover_comp(c); }
float stage_hover_learned(const struct stage_controller *c) { return c->cfg.hover; }
/* The pilot adopts a hover thrust during a run (PAR 131 in flight): the
 * feedforward takes the new value and the climb integral the difference, so
 * the thrust does not jump; learning continues around the new value. */
void stage_adopt_hover(struct stage_controller *c, float hover)
{
    if (!c->active || !(hover >= .05f && hover <= .8f)) return;
    if (c->mode >= STAGE_HEIGHT) c->climb_integral += (c->cfg.hover - hover) * hover_comp(c);
    c->cfg.hover = hover;
    c->hover_initial = hover;
}

static float stick(float x);
static void enter(struct stage_controller *c, enum stage_mode mode, const struct stage_input *in)
{
    const enum stage_mode previous = c->mode;
    const float learned = c->climb_integral; /* before it is re-seeded below */
    /* Losing flow invalidates the old local position. While both modes
     * own a valid lock, changing the manoeuvre must preserve its ground mark. */
    if (!flow_mode(previous) || !flow_mode(mode)) {
        c->planned = false;
        c->holding = false;
        c->wind_x = c->wind_y = 0;
        c->x_ref = in->xy_ok ? in->x : 0.f;
        c->y_ref = in->xy_ok ? in->y : 0.f;
        c->vel_d_init = false;
        c->vel_d_x = c->vel_d_y = 0.f;
    }
    if (previous < STAGE_HEIGHT || mode < STAGE_HEIGHT) {
        c->climb_integral = bounded(c->output.collective - hover_now(c), -.12f, .12f);
    }
    if (previous < STAGE_HEIGHT || mode < STAGE_HEIGHT || previous == STAGE_LAND) {
        /* A landing target is ground level. Capture current altitude if
         * the pilot cancels descent; retain the speed-loop thrust trim. */
        c->height_ref = in->height_ok ? in->height : 0.f;
        c->height_hold = true;
        if (previous == STAGE_LAND && mode >= STAGE_HEIGHT)
            c->vertical_pickup = stick(in->lift) != 0.f;
    }
    if (previous < STAGE_HEIGHT && mode >= STAGE_HEIGHT) {
        /* The smoothed climb target starts at the measured climb. */
        c->climb_cmd = in->height_ok ? in->climb : 0.f;
        /* The knob owns the height only after it is turned (vertical()). */
        c->knob_caught = false;
        c->knob_prev = stage_knob_height(c, in->height_knob);
    }
    if (previous < STAGE_HEIGHT || mode < STAGE_HEIGHT) {
        c->yaw_ref = in->angle[2];
        c->heading_hold = true;
    }
    c->mode = mode;
    c->output.yaw_rate_valid = false;
    c->reason = STAGE_OK;
    c->rest_s = c->plan_zero_s = 0;
    /* A receiver-loss descent keeps its start height and touchdown progress
     * across the fallbacks it goes through on the way down. */
    if (!c->rc_loss) { c->contact_s = 0; c->ground_contact_s = 0; c->touch_unload = 0; }
    c->landing_flow_recent = c->landing_descended = false;
    c->braking = false;
    if (!c->rc_loss) c->takeoff_clearance = in->height_ok ? in->height : 0.f;
    c->manual_stick = in->throttle;
    c->manual_collective = c->output.collective;
    if (mode == STAGE_MANUAL && previous >= STAGE_HEIGHT && c->cfg.hover > 0.f) {
        /* Height lost: hold the steady estimate of hover thrust (feedforward
         * and the learned climb integral), not a command that was climbing. */
        const float tilt = bounded(stage_cos(in->angle[0]) * stage_cos(in->angle[1]), par(PARAM_TILT_COMP_FLOOR), 1.f);
        c->manual_collective = bounded(hover_now(c) / tilt + learned,
                                       par(PARAM_HEIGHT_THRUST_MIN), par(PARAM_HEIGHT_THRUST_MAX));
    }
    if (mode != STAGE_MANUAL) c->knob_thrust = c->pilot_manual = false;
    if (mode == STAGE_MANUAL) c->on_ground = c->takeoff = false;
    c->step_down = c->step_up = false;
    c->step_s = 0;
    c->resume_s = 0;
}

enum stage_result stage_begin(struct stage_controller *c, enum stage_mode mode,
                              bool preview, const struct stage_config *cfg,
                              const struct stage_input *in)
{
    if (c->active) return STAGE_BAD_MODE;
    const bool grounded = in->height_ok && in->height <= cfg->ground_height + par(PARAM_RESTING_HEIGHT);
    if (mode>=STAGE_MOVE && in->xy_recovering && !grounded) return c->reason=STAGE_BAD_FLOW;
    enum stage_result r = ready(mode, cfg, in);
    if (r == STAGE_BAD_FLOW && grounded) r = ready(STAGE_HEIGHT, cfg, in);
    if (r != STAGE_OK) return c->reason = r;
    if (cfg->tuning.wind_gain > STAGE_WIND_GAIN_MAX) return c->reason = STAGE_BAD_CONFIG;
    for (unsigned group=STAGE_MANUAL;group<=STAGE_LAND;group++) {
        if (!cfg->tuning.value[group-STAGE_MANUAL][0]) continue;
        int32_t values[4];
        const unsigned n=stage_tune_read(&cfg->tuning,group,values);
        if (!valid_tuning(group,values,n)) return c->reason=STAGE_BAD_CONFIG;
    }
    /* Live starts: manual hop requires low thrust knob; height/position steps
     * require lift stick not pushed up and height knob at the bottom. */
    if (!preview && mode == STAGE_MANUAL && in->throttle > par(PARAM_HOP_START_KNOB))
        return c->reason = STAGE_LOW_THROTTLE_REQUIRED;
    if (!preview && mode != STAGE_MANUAL &&
        (stick(in->lift) > 0.f || (mode != STAGE_LAND && in->height_knob > par(PARAM_HEIGHT_START_KNOB)))) /* v3.3: the knob works in steps 5-7, so it starts down in all of them */
        return c->reason = STAGE_LOW_THROTTLE_REQUIRED;
    const bool resting = in->height_ok && in->height <= cfg->ground_height + par(PARAM_RESTING_HEIGHT);
    if (mode == STAGE_LAND && (resting || !preview)) return c->reason = STAGE_BAD_HEIGHT; /* entered in the air only */
    if (!preview && mode != STAGE_MANUAL &&
        (!within(cfg->ground_height, RANGE_MIN_DISTANCE_M, .5f) || !resting))
        return c->reason = !within(cfg->ground_height, RANGE_MIN_DISTANCE_M, .5f) ? STAGE_BAD_CONFIG : STAGE_BAD_HEIGHT;
    /* A live start of steps 5-7 needs the height sensors its step flies on
     * (height_faults); in the air a fault degrades by itself (run()). */
    if (!preview && mode != STAGE_MANUAL && (in->health & height_faults(mode))) return c->reason = STAGE_BAD_HEIGHT;
    *c = (struct stage_controller){.active = true, .cfg = *cfg, .preview = preview};
    c->target = mode;
    c->hover_initial = cfg->hover;
    c->cell_v_lp = within(in->cell_v, 2.5f, 4.5f) ? in->cell_v : 0.f;
    for (unsigned i = 0; i < 3u; ++i) c->pid[i].gains = cfg->rate[i];
    c->output.collective = mode >= STAGE_HEIGHT && !resting ? cfg->hover : 0.f;
    c->knob_thrust = mode == STAGE_MANUAL;
    c->spool = 1.f;
    c->relax_blend = 1.f; /* the ground relax starts only once the craft has been seen resting */
    enter(c, mode, in);
    c->on_ground = mode != STAGE_MANUAL && resting;
    c->flow_acquired = !c->on_ground && in->xy_ok && !in->xy_recovering;
    /* The knob owns nothing at START: it takes over once turned by KNOB_STEP
     * from where it sits (enter() recorded that position). */
    c->knob_caught = false;
    c->manual_stick = c->manual_collective = 0;
    return STAGE_OK;
}

enum stage_result stage_switch(struct stage_controller *c, enum stage_mode mode,
                               const struct stage_input *in)
{
    if (!c->active) return STAGE_INACTIVE;
    if (c->rc_loss) return STAGE_BAD_RC;
    if (mode == STAGE_MANUAL) {
        /* The pilot's stepped thrust (SWA down in step 5): from the steady
         * hover estimate, or what a fallback already holds. Never from the
         * hop or from rest. It cancels a latched landing. */
        if (c->knob_thrust || c->on_ground) return STAGE_BAD_MODE;
        const enum stage_result r = ready(STAGE_MANUAL, &c->cfg, in);
        if (r != STAGE_OK) return r;
        if (c->mode != STAGE_MANUAL) enter(c, STAGE_MANUAL, in);
        c->pilot_manual = true;
        c->resume_mode = (enum stage_mode)0;
        c->land_request = false;
        return STAGE_OK;
    }
    /* Manual level with the motors stopped and resting: the height stage
     * starts resting too (motors stay stopped until the pilot climbs). */
    /* Flow diverged this run: no flow level until SWA has been lowered. */
    if (c->flow_diverged && flow_mode(mode) && mode != STAGE_LAND) return STAGE_BAD_FLOW;
    const bool parked = c->mode == STAGE_MANUAL && c->output.collective <= .015f && in->height_ok &&
        in->height <= c->cfg.ground_height + par(PARAM_RESTING_HEIGHT);
    const bool grounded = (c->on_ground || parked) && mode >= STAGE_HEIGHT;
    enum stage_result r = ready(mode, &c->cfg, in);
    if (r == STAGE_BAD_FLOW && grounded) r = ready(STAGE_HEIGHT, &c->cfg, in);
    if (r != STAGE_OK && !(grounded && r == STAGE_BAD_HEIGHT)) return r;
    if (mode == c->mode) { c->resume_mode = (enum stage_mode)0; return STAGE_OK; }
    if (mode>=STAGE_MOVE && in->xy_recovering && !grounded) return STAGE_BAD_FLOW;
    if (!c->preview && mode >= STAGE_HEIGHT && !within(c->cfg.ground_height, RANGE_MIN_DISTANCE_M, .5f))
        return STAGE_BAD_CONFIG;
    if (!c->preview && mode >= STAGE_HEIGHT && c->mode == STAGE_MANUAL && !parked &&
        (in->height < c->cfg.ground_height + par(PARAM_AIRBORNE_HEIGHT) || __builtin_fabsf(in->climb) > par(PARAM_SWITCH_UP_CLIMB)))
        return STAGE_BAD_HEIGHT;
    if (mode == STAGE_LAND && in->height < c->cfg.ground_height + par(PARAM_AIRBORNE_HEIGHT))
        return STAGE_BAD_HEIGHT;
    if (!c->preview && mode >= STAGE_HEIGHT && c->mode == STAGE_MANUAL)
        c->vertical_pickup = stick(in->lift) != 0.f;
    const bool on_ground = c->on_ground, takeoff = c->takeoff;
    c->resume_mode = (enum stage_mode)0; /* the pilot's choice replaces a pending resume */
    enter(c, mode, in);
    if (mode >= STAGE_HEIGHT) {
        c->on_ground = on_ground || parked;
        c->takeoff = takeoff && !parked;
        if (!c->on_ground && in->xy_ok && !in->xy_recovering) c->flow_acquired = true;
    }
    return STAGE_OK;
}

float stage_knob_thrust(float t)
{
    return t <= .015f ? 0.f : bounded(t, 0, 1.f) * par(PARAM_KNOB_THRUST_MAX);
}

/* Height knob works in steps 5 to 7 over ground..KNOB_FULL. Above that range
 * it is ignored; back inside, it takes over once turned by KNOB_STEP. Inside
 * the range, whichever of the knob and lift stick moved last owns the height. */
static bool knob_owns_height(const struct stage_controller *c, const struct stage_input *in)
{
    if (c->target < STAGE_HEIGHT || c->target == STAGE_LAND) return false;
    return !in->height_ok || in->height <= c->cfg.ground_height + par(PARAM_KNOB_FULL) + .1f;
}

/* Height knob: up to 2 % is the ground, then linear to KNOB_FULL above it. */
float stage_knob_height(const struct stage_controller *c, float t)
{
    return c->cfg.ground_height + par(PARAM_KNOB_FULL) * bounded((t - .02f) / .98f, 0, 1.f);
}

/* Stepped thrust (SWA down in step 5, or the range lost): it holds the steady
 * hover estimate it started from. The lift stick past STEP_ZONE down takes
 * one STEP_THRUST off at once and another every STEP_REPEAT_MS while held;
 * past STEP_ZONE up adds one step once the stick comes back (one per push).
 * Centred, nothing changes. A requested landing, or SWA middle, allows no
 * step up.
 * The thrust never goes below STEP_FLOOR of the hover thrust in the air:
 * stepping down past it holds the floor; motors stop and the run ends as
 * landed only once touchdown is detected at the floor for TOUCH_MS. */
static float stepped(struct stage_controller *c, const struct stage_input *in, float dt)
{
    const float zone = par(PARAM_STEP_ZONE), step = par(PARAM_STEP_THRUST);
    const float lift = in->lift;
    if (lift <= -zone) {
        c->step_s += dt;
        if (!c->step_down || c->step_s >= par(PARAM_STEP_REPEAT_MS)) {
            c->manual_collective -= step;
            c->step_down = true;
            c->step_s = 0;
        }
    } else if (lift > -.5f * zone) c->step_down = false;
    if (lift >= zone) c->step_up = true;
    else if (c->step_up && lift < .5f * zone) {
        c->step_up = false;
        if (!c->land_request && !c->descend) c->manual_collective += step;
    }
    const float idle = par(PARAM_MOTOR_IDLE);
    /* In-air floor: STEP_FLOOR of voltage-compensated hover thrust (at least
     * motor idle) so stepped descent remains controllable until touchdown. */
    const float floor_hover = par(PARAM_STEP_FLOOR) * hover_now(c);
    const float floor = floor_hover > idle ? floor_hover : idle;
    c->manual_collective = bounded(c->manual_collective, floor, par(PARAM_HEIGHT_THRUST_MAX));
    const float a2 = c->accel_ef_lp[0] * c->accel_ef_lp[0] + c->accel_ef_lp[1] * c->accel_ef_lp[1] +
                     c->accel_ef_lp[2] * c->accel_ef_lp[2];
    /* Touchdown at the floor: while the range is valid as before (within
     * TOUCH_HEIGHT of the ground, no climb); without it (the usual reason
     * to be on stepped thrust) the accelerometer alone: the earth-frame
     * acceleration (1 Hz low-pass) below 1 m/s^2 means the specific force is
     * 1 g, which at the floor (0.5 g of thrust) only the ground can supply;
     * in the air at the floor it reads about 5 m/s^2 down. Quiet roll and
     * pitch rates, for TOUCH_MS (ArduPilot land_detector.cpp: motors at their
     * lower limit, LAND_DETECTOR_ACCEL_MAX 1 m/s^2, LAND_DETECTOR_TRIGGER_SEC
     * 1 s; PX4 land detector likewise). "At the floor" counts from two steps
     * above it: a craft that touches down while the thrust is still stepping
     * down does not wait those steps out; in the air there it still reads
     * at least 2.2 m/s^2 down (0.67 of the hover thrust, +15 % of ground
     * effect), well clear of the 1 m/s^2. */
    const bool touchdown = c->manual_collective <= floor + 2.f * step + 1e-4f && a2 < 1.f &&
        __builtin_fabsf(c->touch_rate_lp[0]) < par(PARAM_TOUCH_RATE) && __builtin_fabsf(c->touch_rate_lp[1]) < par(PARAM_TOUCH_RATE) &&
        (!in->height_ok || (__builtin_fabsf(in->height - c->cfg.ground_height) < par(PARAM_TOUCH_HEIGHT) &&
                            __builtin_fabsf(in->climb) < par(PARAM_TOUCH_CLIMB)));
    c->contact_s = touchdown ? c->contact_s + dt : 0.f;
    if (c->contact_s >= par(PARAM_TOUCH_MS)) { stage_end(c, STAGE_LANDED); return 0; }
    return c->manual_collective;
}

/* One ground axis of the speed setpoint: approach the target speed with the
 * acceleration bounded by a_max and its change bounded by jerk, never
 * overshooting. Returns the planned acceleration (feedforward). */
static float shape(float *v, float *a, float target, float a_max, float jerk, float dt)
{
    const float e = target - *v;
    const float reach = stage_sqrt(2.f * jerk * __builtin_fabsf(e));
    float want = bounded(e > 0 ? reach : -reach, -a_max, a_max);
    want = bounded(want, -__builtin_fabsf(e) / dt, __builtin_fabsf(e) / dt);
    *a += bounded(want - *a, -jerk * dt, jerk * dt);
    *v += *a * dt;
    if ((target - *v) * e <= 0.f) { *v = target; *a = 0; }
    return *a;
}

/* Translation (flow stages). The right stick sets a ground speed in the
 * heading frame (full stick = travel speed). The speed setpoint follows it
 * with bounded acceleration and jerk; releasing the stick plans a braking
 * deceleration to zero at once (no coasting, no delay), and once the craft
 * has actually stopped the position is locked there. Tilt = planned
 * acceleration as an angle (feedforward) + velocity P on the error + the
 * learned wind trim, limited to the tilt limit. Stages without translation
 * (position hold, turn in place) are the released case throughout. */
static void horizontal(struct stage_controller *c, const struct stage_input *in, float dt,
                       bool thrust_limited)
{
    struct stage_output *o = &c->output;
    const float cy = stage_cos(in->angle[2]), sy = stage_sin(in->angle[2]);
    if (c->mode == STAGE_HOLD || c->mode == STAGE_YAW) {
        /* Position hold with a nudge (ArduPilot PosHold): the right stick
         * releases the lock and leans the craft directly, at most
         * CORRECTION_TILT (as in the height stage), on top of the learned
         * wind trim. Released, the plan starts from the measured speed,
         * brakes to zero and locks the new position. */
        float f = stick(in->forward), r = stick(in->right);
        if (f != 0.f || r != 0.f) {
            const float tilt = par(PARAM_CORRECTION_TILT);
            float roll = tilt * r, pitch = -tilt * f;
            limit_vector(&roll, &pitch, tilt);
            c->holding = c->braking = c->planned = false;
            c->rest_s = c->plan_zero_s = 0;
            o->vx = in->vx; o->vy = in->vy;
            o->pitch = pitch - (cy * c->wind_x + sy * c->wind_y);
            o->roll = roll - sy * c->wind_x + cy * c->wind_y;
            limit_vector(&o->pitch, &o->roll, setting(c,STAGE_MANUAL,1));
            o->holding = o->braking = false;
            return;
        }
    }
    float forward = moves(c->mode) ? stick(in->forward) : 0.f;
    float right = moves(c->mode) ? stick(in->right) : 0.f;
    limit_vector(&forward, &right, 1.f);
    /* Travel speed, capped where the flow could no longer measure it. */
    const float vmax = flow_speed_limit(in);
    const float speed = setting(c,STAGE_MOVE,0) < vmax ? setting(c,STAGE_MOVE,0) : vmax;
    const float tx_v = speed * (cy * forward - sy * right);
    const float ty_v = speed * (sy * forward + cy * right);
    const bool released = forward == 0 && right == 0;
    if (!c->planned) {
        /* Start the plan from the measured motion: no step on entry. */
        c->plan_vx = in->vx; c->plan_vy = in->vy;
        c->plan_ax = c->plan_ay = 0;
        if (!c->holding) { c->x_ref = in->x; c->y_ref = in->y; }
        c->planned = true;
    }
    float ax = 0, ay = 0;
    c->braking = released && !c->holding;
    /* Share the acceleration and jerk limits between the axes along the
     * remaining speed change, so a diagonal is not sqrt(2) harder. */
    const float ex = (released ? 0.f : tx_v) - c->plan_vx, ey = (released ? 0.f : ty_v) - c->plan_vy;
    const float e = stage_sqrt(ex * ex + ey * ey);
    const float wx = e > 1e-6f ? __builtin_fabsf(ex) / e : .7071f, wy = e > 1e-6f ? __builtin_fabsf(ey) / e : .7071f;
    /* Horizontal speed step test (kind 3), phases 1 and 3: a raw step of
     * the speed setpoint into the velocity loop (no plan, no feedforward). */
    const bool speed_step = c->steptest.kind == 3u && !c->steptest.paused && (c->steptest.phase == 1u || c->steptest.phase == 3u);
    /* v3.5 F4: continuous position-target closed loop during stick translation
     * and braking (parameter 246 = 1, ArduPilot/PX4 style); 0 restores v3.4. */
    const bool pos_track = stage_param(PARAM_POS_TRACK_MODE) != 0 && !speed_step && !in->xy_recovering;
    if (speed_step) {
        const float a = c->steptest.phase == 1u ? c->steptest.amplitude : -c->steptest.amplitude;
        c->plan_vx = a * c->steptest.dir_x; c->plan_vy = a * c->steptest.dir_y;
        limit_vector(&c->plan_vx, &c->plan_vy, vmax);
        c->plan_ax = c->plan_ay = 0;
        c->holding = c->braking = false;
        c->rest_s = c->plan_zero_s = 0;
    } else if (!released) {
        c->rest_s = c->plan_zero_s = 0;
        if (c->holding) { c->holding = false; }
        const float a_max = setting(c,STAGE_MOVE,2), jerk = setting(c,STAGE_MOVE,3);
        ax = shape(&c->plan_vx, &c->plan_ax, tx_v, wx * a_max + 1e-4f, wx * jerk + 1e-3f, dt);
        ay = shape(&c->plan_vy, &c->plan_ay, ty_v, wy * a_max + 1e-4f, wy * jerk + 1e-3f, dt);
        if (pos_track) {
            c->x_ref += c->plan_vx * dt; c->y_ref += c->plan_vy * dt;
            float lx = c->x_ref - in->x, ly = c->y_ref - in->y;
            limit_vector(&lx, &ly, .40f);
            c->x_ref = in->x + lx; c->y_ref = in->y + ly;
        }
    } else if (!c->holding) {
        const float decel = setting(c,STAGE_BRAKE,3), jerk = setting(c,STAGE_MOVE,3);
        ax = shape(&c->plan_vx, &c->plan_ax, 0, wx * decel + 1e-4f, wx * jerk + 1e-3f, dt);
        ay = shape(&c->plan_vy, &c->plan_ay, 0, wy * decel + 1e-4f, wy * jerk + 1e-3f, dt);
        if (pos_track) {
            c->x_ref += c->plan_vx * dt; c->y_ref += c->plan_vy * dt;
            float lx = c->x_ref - in->x, ly = c->y_ref - in->y;
            limit_vector(&lx, &ly, .40f);
            c->x_ref = in->x + lx; c->y_ref = in->y + ly;
        }
        const float stop_speed=setting(c,STAGE_BRAKE,1);
        const bool planned_stop = c->plan_vx == 0 && c->plan_vy == 0;
        if (planned_stop && !in->xy_recovering) c->plan_zero_s += dt;
        if (planned_stop && in->vx * in->vx + in->vy * in->vy <= stop_speed * stop_speed) {
            if (!in->xy_recovering) c->rest_s += dt;
        }
        else c->rest_s = 0;
        /* Locked once really stopped; or, when a steady push (wind, centre of
         * mass, trim) keeps it creeping, after BRAKE_LOCK_MS: the position
         * loop and the wind integral then hold it there. Anchoring x_ref/y_ref
         * at the stopped point guarantees zero post-stop rebound even under an
         * unlearned trim bias, while continuous pos_track already held the
         * braking trajectory all the way to the stop. */
        if (!in->xy_recovering && (c->rest_s >= setting(c,STAGE_BRAKE,2) || c->plan_zero_s >= par(PARAM_BRAKE_LOCK_MS))) {
            c->braking = false;
            c->x_ref = in->x;
            c->y_ref = in->y;
            c->holding = true;
        }
    }
    if (c->holding) {
        const float gain=setting(c,STAGE_HOLD,0);
        c->plan_vx = gain * (c->x_ref - in->x);
        c->plan_vy = gain * (c->y_ref - in->y);
        limit_vector(&c->plan_vx, &c->plan_vy, setting(c,STAGE_HOLD,1) < vmax ? setting(c,STAGE_HOLD,1) : vmax);
        c->plan_ax = c->plan_ay = 0;
        ax = ay = 0;
    }
    o->vx = c->plan_vx;
    o->vy = c->plan_vy;
    float pos_vx = 0.f, pos_vy = 0.f;
    if (pos_track && !c->holding) {
        const float hold_p = setting(c, STAGE_HOLD, 0);
        pos_vx = hold_p * (c->x_ref - in->x);
        pos_vy = hold_p * (c->y_ref - in->y);
        limit_vector(&pos_vx, &pos_vy, .25f);
    }
    const float dx = o->vx + pos_vx - in->vx, dy = o->vy + pos_vy - in->vy;
    /* Velocity error and planned acceleration become small tilt angles. */
    const float gain=c->braking ? setting(c,STAGE_BRAKE,0) : setting(c,STAGE_MOVE,1);
    const float tilt_limit=setting(c,STAGE_MANUAL,1);
    float tx=gain*dx + stage_atan2(ax, 9.81f), ty=gain*dy + stage_atan2(ay, 9.81f);
    /* v3.5 F4: 5 Hz low-pass derivative damping on fused velocity in->vx/vy
     * (PX4 MPC_XY_VEL_D_ACC; derivative-on-measurement, never raw accel_ne). */
    if (!c->vel_d_init || dt <= 0.f) {
        c->vel_prev_x = in->vx; c->vel_prev_y = in->vy;
        c->vel_d_x = c->vel_d_y = 0.f;
        c->vel_d_init = true;
    } else {
        const float dvx = bounded((in->vx - c->vel_prev_x) / dt, -10.f, 10.f);
        const float dvy = bounded((in->vy - c->vel_prev_y) / dt, -10.f, 10.f);
        c->vel_prev_x = in->vx; c->vel_prev_y = in->vy;
        const float dk = bounded(dt / (.032f + dt), 0.f, 1.f);
        c->vel_d_x += (dvx - c->vel_d_x) * dk;
        c->vel_d_y += (dvy - c->vel_d_y) * dk;
    }
    const float vel_kd = par(PARAM_VEL_XY_D);
    if (vel_kd > 0.f) {
        float dtx = -vel_kd * c->vel_d_x, dty = -vel_kd * c->vel_d_y;
        limit_vector(&dtx, &dty, .5f * tilt_limit);
        tx += dtx; ty += dty;
    }
    {
        /* Velocity-loop integral: learns only under a real position lock so a
         * steady push (wind, centre of mass off the thrust axis, IMU trim)
         * no longer leaves a standing offset. Kept in ground coordinates so
         * turning in place never rotates it, and kept while flying so the
         * next stop starts trimmed. */
        const unsigned wind_gain = c->cfg.tuning.wind_gain ? c->cfg.tuning.wind_gain : STAGE_WIND_GAIN_DEFAULT;
        const float x=tx+c->wind_x, y=ty+c->wind_y;
        const bool tilt_limited=x*x+y*y>=tilt_limit*tilt_limit && x*dx+y*dy>0;
        if (c->holding && c->mode!=STAGE_LAND && !in->xy_recovering && !thrust_limited && !tilt_limited) {
            const float step=.001f*wind_gain*dt;
            c->wind_x+=step*dx; c->wind_y+=step*dy;
            limit_vector(&c->wind_x,&c->wind_y,par(PARAM_WIND_LIMIT)*tilt_limit);
        }
        tx+=c->wind_x; ty+=c->wind_y;
    }
    o->pitch=-(cy*tx+sy*ty);
    o->roll=-sy*tx+cy*ty;
    limit_vector(&o->pitch, &o->roll, tilt_limit);
    o->holding = c->holding;
    o->braking = c->braking;
}

/* Sink rate allowed at 'above' metres over the slow zone of a descent:
 * the slow rate inside it, and above it a profile the climb target can
 * still slow down along at CLIMB_ACCEL_UP (v^2 = slow^2 + 2 a d), so the
 * craft enters the zone at the slow rate although its target is
 * acceleration-limited (otherwise slowing from 0.45 to 0.08 m/s took
 * 0.37 s and 10 cm of the zone). Negative (a climb rate). */
static float sink_limit(float slow, float above)
{
    return above > 0.f ? -stage_sqrt(slow * slow + 2.f * par(PARAM_CLIMB_ACCEL_UP) * above) : -slow;
}

static void vertical(struct stage_controller *c, const struct stage_input *in, float dt,
                     bool landing_range_only)
{
    struct stage_output *o = &c->output;
    const float ground = c->cfg.ground_height;
    if (stick(in->lift) == 0.f) c->vertical_pickup = false;
    float climb_stick = c->vertical_pickup ? 0.f : stick(in->lift);
    const bool descending = c->mode == STAGE_LAND || c->rc_loss;
    const float max_climb=setting(c,STAGE_HEIGHT,0);
    /* Height knob (every stage after the hop): bottom = the ground, top =
     * KNOB_FULL. The lift stick climbs or descends at a rate set by its
     * deflection and holds the height where it is released. Whichever was
     * moved last owns the target: a stick input releases the knob and leaves
     * it where it sits; turning the knob by KNOB_STEP or more from there
     * takes the target to the knob's height (approached at the climb limit)
     * and the knob keeps it until the stick is moved again. */
    const float knob = stage_knob_height(c, in->height_knob);
    const bool knob_live = knob_owns_height(c, in);
    if (!knob_live) { c->knob_caught = false; c->knob_prev = knob; } /* turns made out of range do not count later */
    if (c->land_request || c->descend) {
        /* Landing requested, or SWA middle in step 5 (descend): the target is
         * the ground and the knob is ignored. A requested landing lets the
         * pilot only descend faster; SWA middle ignores the lift stick. */
        if (climb_stick > 0.f || c->descend) climb_stick = 0.f;
        if (c->descend) c->takeoff = false;
        c->knob_caught = false;
        if (climb_stick == 0.f) { c->height_ref = ground; c->height_hold = true; }
    }
    if (!descending && !c->land_request && !c->descend) {
        if (climb_stick != 0.f) { c->knob_caught = false; c->knob_prev = knob; }
        else if (knob_live && !c->knob_caught && __builtin_fabsf(knob - c->knob_prev) >= par(PARAM_KNOB_STEP)) c->knob_caught = true;
        if (c->knob_caught) { c->knob_prev = knob; c->height_ref = knob; c->height_hold = true; }
    }
    if (!descending && c->on_ground) {
        /* Resting: motors stopped until the stick goes up or the caught knob
         * selects a height above the ground. A requested landing is done. */
        if (c->land_request) { stage_end(c, STAGE_LANDED); return; }
        c->contact_s = 0;
        c->climb_integral = 0;
        c->climb_cmd = 0;
        o->height = ground;
        /* Take-off: the stick up or the caught knob, and never with SWA
         * below its top position (descend; the link also parks it). */
        if (c->descend || c->no_takeoff ||
            (climb_stick <= 0.f && !(c->knob_caught && knob >= ground + par(PARAM_TAKEOFF_CLEARANCE)))) {
            c->height_ref = ground;
            o->collective = 0;
            return;
        }
        c->on_ground = false;
        c->takeoff = true;
        c->spool = 0;
        /* The take-off target is the clearance above the stored ground
         * (the caught knob may ask for more), never the measured height:
         * the craft has not left the ground yet. */
        if (climb_stick > 0.f) c->height_ref = ground + par(PARAM_TAKEOFF_CLEARANCE);
    }
    if (descending) {
        /* Receiver-loss values are independent of the landing experiment. */
        const float clearance=c->rc_loss ? par(PARAM_RC_SLOW_HEIGHT) : setting(c,STAGE_LAND,2);
        const float fast=c->rc_loss ? par(PARAM_RC_DESCENT) : setting(c,STAGE_LAND,0);
        const float slow=c->rc_loss ? par(PARAM_RC_SLOW) : setting(c,STAGE_LAND,1);
        o->climb = larger(-fast, sink_limit(slow, in->height - c->cfg.ground_height - clearance));
        c->height_ref = c->cfg.ground_height;
    } else if (c->takeoff) {
        /* Leave ground effect at a guaranteed speed up to the take-off
         * clearance; pulling the stick down or the knob to the bottom aborts. */
        if (climb_stick < 0.f || (c->knob_caught && knob <= ground + .02f)) c->takeoff = false;
        if (climb_stick != 0.f) {
            o->climb = max_climb * climb_stick;
            /* Climbing on the stick: the target is where the stick is
             * taking it, at least the take-off clearance until it is reached. */
            c->height_ref = c->takeoff ? larger(in->height, ground + par(PARAM_TAKEOFF_CLEARANCE)) : in->height;
            c->height_hold = false;
        } else {
            if (!c->knob_caught && c->height_ref < ground + par(PARAM_TAKEOFF_CLEARANCE))
                c->height_ref = ground + par(PARAM_TAKEOFF_CLEARANCE);
            c->height_hold = true;
            o->climb = bounded(setting(c,STAGE_HEIGHT,1) * (c->height_ref - in->height), -max_climb, max_climb);
        }
        if (c->takeoff) {
            /* Shape take-off climb speed along v^2 = a d within stopping
             * distance of the target clearance to avoid vertical overshoot. */
            const float room = larger(c->height_ref, ground + par(PARAM_TAKEOFF_CLEARANCE)) - in->height;
            const float shaped = room > 0.f ? stage_sqrt(par(PARAM_CLIMB_ACCEL_DOWN) * room) : 0.f;
            const float assured = shaped < par(PARAM_TAKEOFF_SPEED) ? shaped : par(PARAM_TAKEOFF_SPEED);
            if (o->climb < assured) o->climb = assured;
        }
        if (in->height >= ground + par(PARAM_TAKEOFF_CLEARANCE)) c->takeoff = false;
    } else if (climb_stick != 0.f) {
        o->climb = max_climb * climb_stick;
        /* Ceiling: the stick climbs no higher than HEIGHT_CEILING above the
         * ground (inside the 6 m range of the time-of-flight sensor) and, in the
         * flow steps, than 0.9 of FLOW_MAX_HEIGHT (ceiling()). */
        if (o->climb > 0.f && in->height >= ceiling(c)) o->climb = 0;
        c->height_ref = in->height;
        c->height_hold = false;
    } else if (c->steptest.kind == 1u && steptest_driving(c)) {
        /* Climb-rate step: +A, 0, -A, 0 straight into the climb loop. */
        const unsigned phase = c->steptest.phase;
        o->climb = phase == 1u ? c->steptest.amplitude : phase == 3u ? -c->steptest.amplitude : 0.f;
        c->height_ref = in->height;
        c->height_hold = false;
    } else {
        if (!c->height_hold && __builtin_fabsf(in->climb) <= par(PARAM_HOLD_CAPTURE)) {
            c->height_ref = in->height;
            c->height_hold = true;
        }
        o->climb = c->height_hold ? bounded(setting(c,STAGE_HEIGHT,1) * (c->height_ref - in->height), -max_climb, max_climb) : 0;
    }
    /* SWA middle in step 5: a steady descent at SWA_DESCENT to the ground. */
    if (c->descend && !descending && !c->on_ground) o->climb = -par(PARAM_SWA_DESCENT);
    /* Slow down for the last part of any descent to the ground.
     * v3.5 F3: decouple active pilot down-stick from automatic TUNE.LAND.FLARE
     * so manual landing cuts cleanly through 7-inch ground effect while
     * auto-land, SWA middle descent and knob-to-ground stay soft. */
    if (!descending) {
        float flare = setting(c, STAGE_LAND, 1);
        const float manual_flare = par(PARAM_MANUAL_FLARE_MAX);
        if (!c->land_request && !c->descend && climb_stick < 0.f && manual_flare > flare)
            flare += (-climb_stick) * (manual_flare - flare);
        o->climb = larger(o->climb, sink_limit(flare, in->height - ground - setting(c, STAGE_LAND, 2)));
    }
    /* Held at the ground: maintain at least the flare sink speed until
     * touchdown is detected so ground effect does not hold the craft aloft. */
    if (!descending && !c->takeoff && c->height_hold && c->height_ref <= ground + .04f &&
        !(c->steptest.kind == 1u && steptest_driving(c)) && o->climb > -setting(c,STAGE_LAND,1))
        o->climb = -setting(c,STAGE_LAND,1);
    /* Climb-rate target acceleration limit (ArduPilot PILOT_ACCEL_Z): a
     * stick snap, a knob jump (height P saturating at the climb limit), the
     * take-off speed or the end of a descent ramp the target at
     * CLIMB_ACCEL_UP / CLIMB_ACCEL_DOWN instead of stepping it, so the
     * climb P term never steps the thrust. The climb-rate step test is the
     * one place a true step is wanted. With the default 1 m/s^2 and height
     * P 1.2/s the limit never acts while closing on a held height (the P
     * deceleration is at most 1.2 * 0.45 = 0.54 m/s^2): no added overshoot. */
    if (c->steptest.kind == 1u && steptest_driving(c)) c->climb_cmd = o->climb;
    else c->climb_cmd = bounded(o->climb, c->climb_cmd - par(PARAM_CLIMB_ACCEL_DOWN) * dt,
                                c->climb_cmd + par(PARAM_CLIMB_ACCEL_UP) * dt);
    o->climb = c->climb_cmd;
    o->height = c->height_ref;
    const float error = o->climb - in->climb;
    const float tilt_cos = bounded(stage_cos(in->angle[0]) * stage_cos(in->angle[1]), par(PARAM_TILT_COMP_FLOOR), 1.f);
    const float feedforward = hover_now(c) / tilt_cos;
    const float kp=setting(c,STAGE_HEIGHT,2), ki=setting(c,STAGE_HEIGHT,3);
    const float i_limit = par(PARAM_CLIMB_I_LIMIT);
    const float floor_param = par(PARAM_HEIGHT_THRUST_MIN), idle_floor = par(PARAM_MOTOR_IDLE);
    const float low = floor_param > idle_floor ? floor_param : idle_floor, high = par(PARAM_HEIGHT_THRUST_MAX);
    const float candidate = bounded(c->climb_integral + ki * error * dt, -i_limit, i_limit);
    const float sum = feedforward + kp * error + candidate;
    if (c->spool >= 1.f && !((sum > high && error > 0) || (sum < low && error < 0)))
        c->climb_integral = candidate;
    /* v3.5 F3: PX4 two-stage touchdown Stage 1 (GROUND_CONTACT). When descent
     * is commanded near ground (or without range) and vertical motion stays
     * stalled for 0.25 s with calm low-passed rates, actively unload
     * climb_integral so uneven landing spots (+4..5 cm) and strong ground
     * effect drop cleanly below LAND_THRUST into Stage 2. In free air,
     * unloading immediately induces downward velocity/acceleration and resets
     * ground_contact_s before Stage 2 can ever arm. */
    const bool touch_calm_rate = __builtin_fabsf(c->touch_rate_lp[0]) < par(PARAM_TOUCH_RATE) &&
                                 __builtin_fabsf(c->touch_rate_lp[1]) < par(PARAM_TOUCH_RATE);
    const bool go_around = !descending && !c->land_request && !c->descend && climb_stick > 0.f;
    const bool want_land = !go_around && (descending || c->land_request || c->descend || climb_stick < 0.f || c->height_ref <= ground + .04f);
    /* Stage 1 only acts when valid range shows an uneven landing spot
     * (+35..150 mm above stored ground) or range just went blind at ground
     * level. Never engage in mid-air barometer-only mode (STAGE_FH_RANGE_BAD),
     * where a light down-stick tap must not dump climb_integral. */
    const bool near_or_no_range =
        (in->height_ok && !(in->health & STAGE_FH_RANGE_BAD) &&
         __builtin_fabsf(in->height - ground) >= par(PARAM_TOUCH_HEIGHT) && in->height <= ground + .15f) ||
        (!in->height_ok && c->height_seen_low);
    const float touch_spd2 = 2.f * par(PARAM_TOUCH_SPEED);
    const bool stage1_contact = !c->takeoff && !c->on_ground && c->spool >= 1.f && want_land && o->climb < -.02f &&
        near_or_no_range && __builtin_fabsf(in->climb) < par(PARAM_TOUCH_CLIMB) &&
        __builtin_fabsf(c->accel_lp) < 1.2f && touch_calm_rate &&
        (!in->xy_ok || in->vx * in->vx + in->vy * in->vy < touch_spd2 * touch_spd2);
    if (stage1_contact) {
        c->ground_contact_s += dt;
        const float unload_rate = par(PARAM_LAND_UNLOAD_RATE);
        if (unload_rate > 0.f && c->ground_contact_s >= .25f)
            c->climb_integral = bounded(c->climb_integral - unload_rate * dt, -i_limit, i_limit);
    } else if (!want_land || climb_stick > 0.f || in->climb > par(PARAM_TOUCH_CLIMB) || !near_or_no_range) {
        c->ground_contact_s = 0.f;
    } else {
        c->ground_contact_s = larger(0.f, c->ground_contact_s - dt);
    }
    const float demand = feedforward + kp * error + c->climb_integral;
    o->collective = bounded(demand, low, high);
    {
        /* Hover thrust learning (ArduPilot MOT_HOVER_LEARN): in a steady
         * hold (slow, level within 5 degrees, no climb command, nothing
         * limited) the climb integral moves into the hover thrust with
         * HOVER_LEARN_TC. Feedforward plus integral stay equal (bumpless).
         * The learned value is normalised to STAGE_HOVER_CELL_REF and kept
         * within +-25 % of the start value of the run. Only above
         * HOVER_LEARN_HEIGHT (above ground effect) and without a degrade or
         * bad range sensor. */
        const float tc = par(PARAM_HOVER_LEARN_TC), capture = par(PARAM_HOLD_CAPTURE);
        const bool steady = tc > 0.f && !descending && !c->takeoff && !c->on_ground && !c->land_request &&
            !c->descend && c->spool >= 1.f && c->height_hold && climb_stick == 0.f &&
            !(stage_steptest_running(c) && c->steptest.kind <= 2u) &&
            c->degrade == STAGE_DEG_NONE && !(in->health & STAGE_FH_RANGE_BAD) &&
            in->height - ground >= par(PARAM_HOVER_LEARN_HEIGHT) &&
            __builtin_fabsf(in->climb) < capture && __builtin_fabsf(o->climb) < 2.f * capture &&
            stage_cos(in->angle[0]) * stage_cos(in->angle[1]) > stage_cos(par(PARAM_HOVER_LEARN_TILT)) && demand > low && demand < high;
        if (steady) {
            const float comp = hover_comp(c);
            const float span = par(PARAM_HOVER_LEARN_RANGE);
            const float lo = larger(.05f, (1.f - span) * c->hover_initial), hi = .8f < (1.f + span) * c->hover_initial ? .8f : (1.f + span) * c->hover_initial;
            const float next = bounded(c->cfg.hover + c->climb_integral * dt / tc / comp, lo, hi);
            c->climb_integral -= (next - c->cfg.hover) * comp / tilt_cos;
            c->cfg.hover = next;
        }
    }
    /* Thrust-based touchdown detector (OR-ed with range detectors below): low
     * thrust under commanded descent with near-zero acceleration, climb and
     * angular rate indicates ground contact even if stored resting height drifts. */
    const bool free_contact = !c->takeoff && !go_around && o->climb < -.01f && demand < par(PARAM_LAND_THRUST) * feedforward &&
        __builtin_fabsf(c->accel_lp) < 1.f && __builtin_fabsf(in->climb) < par(PARAM_TOUCH_CLIMB) &&
        touch_calm_rate &&
        (!in->xy_ok || in->vx * in->vx + in->vy * in->vy < par(PARAM_TOUCH_SPEED) * par(PARAM_TOUCH_SPEED));
    if (c->spool < 1.f) {
        c->spool = bounded(c->spool + dt / par(PARAM_SPOOL_MS), 0, 1.f);
        const float idle = par(PARAM_MOTOR_IDLE);
        o->collective = idle + (o->collective - idle) * c->spool;
        /* Bumpless handoff on lift-off during spool-up: seed climb integral
         * from the lift-off thrust so the climb loop takes over smoothly. */
        if (c->takeoff && in->climb > par(PARAM_TOUCH_CLIMB)) {
            c->climb_integral = bounded(o->collective - (feedforward + kp * error), -i_limit, i_limit);
            c->spool = 1.f;
        }
    }
    if (!descending) {
        if (c->takeoff) { c->contact_s = 0; c->ground_contact_s = 0; c->touch_unload = 0; return; }
        /* Landing by the stick: once resting within TOUCH_HEIGHT with low
         * climb and calm rates, unload thrust monotonically and stop motors.
         * Brief ground-rattle blips decay contact_s gently while true lift-off
         * or upward stick immediately resets both timers. */
        const bool range_pos_ok = !go_around && (climb_stick < 0.f || c->height_ref <= ground + .04f) &&
                                  __builtin_fabsf(in->height - ground) < par(PARAM_TOUCH_HEIGHT);
        const bool range_contact = range_pos_ok &&
                                   __builtin_fabsf(in->climb) < par(PARAM_TOUCH_CLIMB) && touch_calm_rate;
        if (range_contact || free_contact) {
            c->contact_s += dt;
        } else if (range_pos_ok && climb_stick <= 0.f && in->climb <= par(PARAM_TOUCH_CLIMB)) {
            c->contact_s = larger(0.f, c->contact_s - dt);
        } else {
            c->contact_s = 0;
            c->touch_unload = 0;
        }
        const float unload_now = bounded(c->contact_s / (.8f * par(PARAM_TOUCH_MS)), 0, 1.f);
        if (c->contact_s <= 0.f) c->touch_unload = 0;
        else if (unload_now > c->touch_unload) c->touch_unload = unload_now;
        o->collective *= 1.f - .9f * c->touch_unload;
        if (c->contact_s >= par(PARAM_TOUCH_MS)) {
            if (c->land_request) { stage_end(c, STAGE_LANDED); return; }
            c->on_ground = true;
            c->contact_s = 0;
            c->ground_contact_s = 0;
            c->touch_unload = 0;
            c->climb_integral = 0;
            c->climb_cmd = 0;
            c->holding = c->braking = false;
            o->collective = 0;
        }
        return;
    }
    /* A normal landing has actually travelled down. Five centimetres
     * exceeds the difference between two nominal +/-2 cm ToF readings. */
    if (c->mode==STAGE_LAND && c->takeoff_clearance-c->cfg.ground_height>=par(PARAM_AIRBORNE_HEIGHT) &&
        c->takeoff_clearance-in->height>=.05f && in->climb<-.02f)
        c->landing_descended = true;
    /* A hovering craft may also read near-zero velocity. Require a measured
     * ground clearance, a completed descent, low motion and sustained unloading. */
    const bool land_pos_ok = c->takeoff_clearance - c->cfg.ground_height >= par(PARAM_AIRBORNE_HEIGHT) &&
                             __builtin_fabsf(in->height - c->cfg.ground_height) < par(PARAM_TOUCH_HEIGHT);
    const bool land_contact = land_pos_ok &&
         __builtin_fabsf(in->climb) < par(PARAM_TOUCH_CLIMB) && touch_calm_rate &&
         (landing_range_only || (c->rc_loss && !in->xy_ok) ||
          in->vx * in->vx + in->vy * in->vy < par(PARAM_TOUCH_SPEED) * par(PARAM_TOUCH_SPEED));
    if (land_contact || free_contact) {
        if (!in->xy_recovering) c->contact_s += dt;
    } else if (land_pos_ok && !in->xy_recovering && in->climb <= par(PARAM_TOUCH_CLIMB)) {
        c->contact_s = larger(0.f, c->contact_s - dt);
    } else {
        c->contact_s = 0;
        c->touch_unload = 0;
    }
    const float land_unload = bounded(c->contact_s, 0, 1.f);
    if (c->contact_s <= 0.f) c->touch_unload = 0;
    else if (land_unload > c->touch_unload) c->touch_unload = land_unload;
    o->collective *= 1.f - .9f * c->touch_unload;
    if (!in->xy_recovering && c->contact_s >= par(PARAM_LAND_CONTACT_MS) && o->collective < par(PARAM_LAND_CUT_THRUST) * hover_now(c))
        stage_end(c, STAGE_LANDED);
}

static bool final_approach(const struct stage_controller *c, const struct stage_input *in)
{
    /* Authorise only the last few centimetres already approached under
     * position lock. Retain working ToF, near-level attitude and slow sink. */
    return c->takeoff_clearance-c->cfg.ground_height >= par(PARAM_AIRBORNE_HEIGHT) &&
           within(in->height-c->cfg.ground_height,-.035f,.08f) &&
           in->height <= FLOW_MIN_DISTANCE_M+.02f &&
           within(in->climb,-.21f,.015f) &&
           __builtin_fabsf(in->angle[0]) < .15f && __builtin_fabsf(in->angle[1]) < .15f &&
           __builtin_fabsf(in->rate[0]) < .15f && __builtin_fabsf(in->rate[1]) < .15f &&
           __builtin_fabsf(in->rate[2]) < .15f;
}

/* ---- Step tests (STEPT) ----
 * kind 1 climb rate +A 1.5 s, 0 1.5 s, -A 1.5 s, 0 1.5 s;
 * kind 2 height +A 4 s, back 4 s; kind 3 ground speed forward A 1.5 s,
 * brake 1.5 s, backward 1.5 s, brake 1.5 s; kind 4 position lock moved
 * forward by A 5 s, back 5 s. Forward is the heading at the start. */
static unsigned steptest_phases(unsigned kind) { return kind == 2u || kind == 4u ? 2u : 4u; }
static float steptest_length(unsigned kind) { return kind == 2u ? 4.f : kind == 4u ? 5.f : 1.5f; }
static bool sticks_centred(const struct stage_input *in)
{
    return stick(in->lift) == 0.f && stick(in->right) == 0.f && stick(in->forward) == 0.f && stick(in->yaw) == 0.f;
}
/* A stick beyond STEPT_STICK of its travel pauses or refuses a step test. */
static bool intervening(const struct stage_input *in)
{
    const float limit = par(PARAM_STEPT_STICK);
    return !within(in->lift, -limit, limit) || !within(in->right, -limit, limit) ||
           !within(in->forward, -limit, limit) || !within(in->yaw, -limit, limit);
}
static void steptest_enter(struct stage_controller *c, const struct stage_input *in)
{
    struct stage_steptest *t = &c->steptest;
    const float a = t->phase == 1u ? t->amplitude : 0.f;
    if (t->kind == 2u) {
        c->height_ref = t->base_h + a;
        if (c->height_ref > ceiling(c)) c->height_ref = ceiling(c);
        c->height_hold = true; c->knob_caught = false;
    }
    if (t->kind == 4u) { c->x_ref = t->base_x + a * t->dir_x; c->y_ref = t->base_y + a * t->dir_y; }
    if (t->kind == 3u && (t->phase == 2u || t->phase == 4u)) c->planned = true; /* brake from the step */
    if (t->kind == 1u && t->phase == STAGE_ST_DONE) { c->height_ref = in->height; c->height_hold = true; }
}

enum stage_steptest_code stage_steptest_start(struct stage_controller *c, unsigned kind,
                                              float amplitude, const struct stage_input *in)
{
    if (!c->active) return STAGE_ST_INACTIVE;
    if (stage_steptest_running(c)) return STAGE_ST_BUSY;
    if (kind < 1u || kind > 4u) return STAGE_ST_KIND;
    if (amplitude == 0.f) amplitude = .3f;
    if (!within(amplitude, .05f, 1.f)) return STAGE_ST_KIND;
    /* Start requires airborne flight on a compatible level with no degrade;
     * initial steadiness is recorded in quality bits rather than refusing. */
    if (c->mode < STAGE_HEIGHT) return STAGE_ST_LEVEL;
    if (c->on_ground || c->takeoff) return STAGE_ST_GROUND;
    if (c->mode == STAGE_LAND || c->land_request || c->descend || c->rc_loss) return STAGE_ST_LANDING;
    if (kind >= 3u && !flow_mode(c->mode)) return STAGE_ST_LEVEL;
    if (c->degrade != STAGE_DEG_NONE || c->resume_mode) return STAGE_ST_DEGRADE;
    if (kind >= 3u && (!in->xy_ok || in->xy_recovering)) return STAGE_ST_FLOW;
    if (kind >= 3u && !c->holding) return STAGE_ST_UNLOCKED;
    if (intervening(in)) return STAGE_ST_STICK;
    const uint8_t quality = (uint8_t)((__builtin_fabsf(in->climb) >= .1f ? STAGE_STQ_CLIMB : 0u) |
        (in->xy_ok && in->vx * in->vx + in->vy * in->vy >= .15f * .15f ? STAGE_STQ_SPEED : 0u) |
        (!c->height_hold ? STAGE_STQ_HEIGHT : 0u));
    c->steptest = (struct stage_steptest){.kind = (uint8_t)kind, .phase = 1, .amplitude = amplitude,
        .mode = (uint8_t)c->mode, .base_h = c->height_ref, .base_x = c->x_ref, .base_y = c->y_ref,
        .dir_x = stage_cos(in->angle[2]), .dir_y = stage_sin(in->angle[2]), .knob = in->height_knob,
        .quality = quality};
    steptest_enter(c, in);
    c->events |= STAGE_EV_STEPTEST;
    return STAGE_ST_OK;
}

/* Runs before the loops. A level change, degrade, landing or height-knob move
 * aborts; a stick beyond STEPT_STICK pauses until sticks remain centred for 1 s. */
static void steptest_tick(struct stage_controller *c, const struct stage_input *in, float dt)
{
    struct stage_steptest *t = &c->steptest;
    if (!stage_steptest_running(c)) return;
    if (c->mode != t->mode || c->degrade != STAGE_DEG_NONE || c->resume_mode) { stage_steptest_abort(c, STAGE_ST_DEGRADE); return; }
    if (c->land_request || c->rc_loss || c->descend || c->on_ground) { stage_steptest_abort(c, STAGE_ST_ENDED); return; }
    if (knob_owns_height(c, in) &&
        __builtin_fabsf(stage_knob_height(c, in->height_knob) - stage_knob_height(c, t->knob)) >= par(PARAM_KNOB_STEP)) {
        stage_steptest_abort(c, STAGE_ST_KNOB); return;
    }
    if (intervening(in)) {
        if (!t->paused) {
            if (t->kind <= 2u) c->height_hold = false;
            else c->holding = c->braking = c->planned = false;
            t->paused = true;
            t->abort_reason = STAGE_ST_PAUSED;
            c->events |= STAGE_EV_STEPTEST;
        }
        t->pause_s = 0;
        return;
    }
    if (t->paused) {
        const bool settled = sticks_centred(in) && (t->kind <= 2u ? c->height_hold : c->holding);
        t->pause_s = settled ? t->pause_s + dt : 0.f;
        if (t->pause_s < 1.f) return;
        const float back = t->phase == 2u ? t->amplitude : 0.f; /* phase 2 of kinds 2, 4 starts at base + A */
        if (t->kind == 2u) t->base_h = c->height_ref - back;
        if (t->kind == 4u) { t->base_x = c->x_ref - back * t->dir_x; t->base_y = c->y_ref - back * t->dir_y; }
        t->paused = false;
        t->abort_reason = 0;
        t->t = 0;
        steptest_enter(c, in);
        c->events |= STAGE_EV_STEPTEST;
        return;
    }
    t->t += dt;
    if (t->t < steptest_length(t->kind)) return;
    t->t = 0;
    t->phase = t->phase >= steptest_phases(t->kind) ? (uint8_t)STAGE_ST_DONE : (uint8_t)(t->phase + 1u);
    steptest_enter(c, in);
    if (t->phase == STAGE_ST_DONE) c->events |= STAGE_EV_STEPTEST;
}

/* Why the craft flies below what was asked, and the matching events. */
static void degrade_update(struct stage_controller *c, const struct stage_input *in)
{
    uint8_t d = STAGE_DEG_NONE;
    const bool height_step = c->target == STAGE_HEIGHT;
    if (!c->active || c->knob_thrust || c->loss_ramp) d = STAGE_DEG_NONE;
    else if (c->mode == STAGE_MANUAL && !c->pilot_manual) d = STAGE_DEG_STEPPED;
    else if (c->flow_diverged && c->mode == STAGE_HEIGHT && flow_mode(c->target)) d = STAGE_DEG_DIVERGE;
    else if (c->mode == STAGE_HEIGHT && flow_mode(c->resume_mode) && c->reason == STAGE_BAD_FLOW) d = STAGE_DEG_FLOW;
    else if (!height_step && c->mode >= STAGE_HEIGHT && (in->health & STAGE_FH_RANGE_BAD)) d = STAGE_DEG_RANGE;
    else if (!height_step && c->mode >= STAGE_HEIGHT && (in->health & STAGE_FH_BARO_BAD)) d = STAGE_DEG_BARO;
    if (d == c->degrade) return;
    if (d == STAGE_DEG_STEPPED) c->events |= STAGE_EV_STEPPED;
    else if (d == STAGE_DEG_NONE || c->degrade == STAGE_DEG_STEPPED) c->events |= STAGE_EV_RECOVER;
    else c->events |= STAGE_EV_DEGRADE;
    c->degrade = d;
}

static enum stage_result run(struct stage_controller *c, const struct stage_input *raw)
{
    if (!c->active) return STAGE_INACTIVE;
    /* Next to the ground the range can read below its 2 cm minimum. Resting,
     * that is the ground; on take-off or touchdown it is bridged for 1 s. */
    struct stage_input ground_in = *raw;
    const struct stage_input *in = &ground_in;
    /* Degrade chain: step 5 relies on the range sensor (barometer fault is a
     * notice only); steps 6-7 hold altitude on either sensor until both fail. */
    const bool height_step = c->target == STAGE_HEIGHT;
    const uint8_t faults = height_faults(c->target);
    c->no_takeoff = c->target != STAGE_MANUAL && (raw->health & faults) != 0;
    if (height_step && (raw->health & faults)) ground_in.height_ok = false;
    if (height_step && (raw->health & STAGE_FH_BARO_BAD)) {
        if (!c->baro_noticed) c->events |= STAGE_EV_BARO_NOTICE;
        c->baro_noticed = true;
    } else c->baro_noticed = false;
    if (ground_in.height_ok) {
        c->height_seen_ms = raw->imu_ms;
        c->height_seen_low = raw->height <= c->cfg.ground_height + par(PARAM_GROUND_LOW);
    } else if (c->mode >= STAGE_HEIGHT && (c->on_ground || (c->contact_s > 0.f && c->height_seen_low) ||
               (c->height_seen_low && raw->imu_ms - c->height_seen_ms <= (uint32_t)stage_param(PARAM_GROUND_GAP_MS)))) {
        ground_in.height_ok = true;
        ground_in.height = c->cfg.ground_height;
        ground_in.climb = 0;
    }
    if (c->on_ground) { c->flow_acquired = false; c->flow_wait_s = 0; }
    else if (in->xy_ok && !in->xy_recovering) { c->flow_acquired = true; c->flow_wait_s = 0; }
    enum stage_result r = ready(c->mode, &c->cfg, in);
    bool flow_absent = false;
    /* Flow needs 8 cm, plus FLOW_GOOD_MS of clean frames above it before
     * in->xy_ok turns true. Resting, taking off, initial post-liftoff flow
     * lock (up to FLOW_GOOD_MS + FLOW_LOCK_EXTRA_MS above NEAR_GROUND), and a
     * pilot descent to the ground fly level through that window without a false
     * STAGE_DEG_FLOW alarm. The automatic LAND stage keeps its stricter rule. */
    const bool to_ground = c->mode != STAGE_LAND && !c->rc_loss &&
        (stick(in->lift) < 0.f || c->height_ref <= c->cfg.ground_height + .04f);
    const float flow_acquire_budget = par(PARAM_FLOW_GOOD_MS) + par(PARAM_FLOW_LOCK_EXTRA_MS);
    const bool acquiring_flow = !c->flow_acquired && !c->rc_loss && c->mode != STAGE_LAND &&
        c->flow_wait_s < flow_acquire_budget;
    if (r == STAGE_BAD_FLOW && (c->on_ground || c->takeoff || acquiring_flow ||
        (to_ground && in->height_ok && in->height < c->cfg.ground_height + par(PARAM_NEAR_GROUND)))) {
        r = ready(STAGE_HEIGHT, &c->cfg, in);
        flow_absent = r == STAGE_OK;
    }
    bool landing_range_only = false;
    if (c->mode == STAGE_LAND && r == STAGE_OK && !in->xy_recovering) {
        c->landing_flow_recent = c->holding && final_approach(c,in) &&
            in->vx*in->vx+in->vy*in->vy < .08f*.08f;
        if (c->landing_flow_recent) c->landing_flow_ms = in->imu_ms;
        c->reason = c->rc_loss ? STAGE_BAD_RC : STAGE_OK; /* a receiver-loss descent keeps reporting it */
    } else if (c->mode == STAGE_LAND && r == STAGE_BAD_FLOW && !in->xy_ok &&
               c->landing_flow_recent && final_approach(c,in)) {
        const uint32_t budget_ms = (uint32_t)(2000.f + 80.f/setting(c,STAGE_LAND,1));
        if (in->imu_ms - c->landing_flow_ms <= budget_ms) {
            landing_range_only = true;
            c->holding = c->braking = false;
            c->wind_x = c->wind_y = 0;
            c->rest_s = 0;
            c->reason = STAGE_BAD_FLOW;
            r = STAGE_OK;
        }
    }
    if (r == STAGE_BAD_FLOW || r == STAGE_BAD_HEIGHT) {
        /* Degrade one level, keep flying, and return by itself once the
         * sensor has been good for RESUME_MS. */
        const enum stage_mode fallback = r == STAGE_BAD_FLOW ? STAGE_HEIGHT : STAGE_MANUAL;
        if (!c->resume_mode && !c->rc_loss) c->resume_mode = c->mode;
        enter(c, fallback, in);
        c->reason = r;
        r = ready(c->mode, &c->cfg, in);
    } else if (r == STAGE_OK && c->resume_mode && !c->rc_loss && c->mode < c->resume_mode) {
        enum stage_result back = ready(c->resume_mode, &c->cfg, in);
        if (back == STAGE_OK && flow_mode(c->resume_mode) && in->xy_recovering) back = STAGE_BAD_FLOW;
        if (c->flow_diverged && flow_mode(c->resume_mode)) back = STAGE_BAD_FLOW; /* latched */
        if (back == STAGE_BAD_FLOW && c->mode == STAGE_MANUAL) back = ready(STAGE_HEIGHT, &c->cfg, in);
        const uint32_t step = c->have_sample && in->imu_ms - c->last_ms <= (uint32_t)stage_param(PARAM_IMU_GRACE_MS) ?
            in->imu_ms - c->last_ms : 0u;
        c->resume_s = back == STAGE_OK ? c->resume_s + .001f * step : 0;
        if (c->resume_s >= par(PARAM_RESUME_MS)) {
            const enum stage_mode target = ready(c->resume_mode, &c->cfg, in) == STAGE_OK && !in->xy_recovering ?
                c->resume_mode : STAGE_HEIGHT;
            if (c->mode == STAGE_MANUAL) c->vertical_pickup = stick(in->lift) != 0.f;
            enter(c, target, in);
            if (target == c->resume_mode) c->resume_mode = (enum stage_mode)0;
            c->reason = STAGE_OK;
        }
    }
    degrade_update(c, in);
    if (r != STAGE_OK) {
        /* An impossible IMU sample (imu_valid) under power ends the run too. */
        if (r == STAGE_BAD_IMU && !c->preview && c->output.collective > 0.f) c->events |= STAGE_EV_CRASH;
        stage_end(c, r);
        return r;
    }
    const uint32_t elapsed = c->have_sample ? in->imu_ms - c->last_ms : IMU_PERIOD_MS;
    /* A read stamped within a millisecond of the previous one is a duplicate
     * of the same sensor period: keep the current output. */
    if (elapsed < 2u) return STAGE_OK;
    if (elapsed > (uint32_t)stage_param(PARAM_IMU_GRACE_MS)) {
        stage_end(c, STAGE_BAD_TIME);
        return STAGE_BAD_TIME;
    }
    c->have_sample = true;
    c->last_ms = in->imu_ms;
    /* After an IMU gap (up to IMU_GRACE_MS) integrate no more than one
     * nominal sample age: the loops must not jump. */
    const float dt = .001f * (elapsed < PID_POWER_IMU_MAX_AGE_MS ? elapsed : PID_POWER_IMU_MAX_AGE_MS);
    struct stage_output *o = &c->output;
    /* A sensor re-anchored the height (range back after the barometer held
     * it): every height reference moves with it, so the craft stays put. */
    if (in->height_reset != 0.f && c->mode >= STAGE_HEIGHT) {
        c->height_ref += in->height_reset;
        c->takeoff_clearance += in->height_reset;
        c->steptest.base_h += in->height_reset;
    }
    if (within(in->cell_v, 2.5f, 4.5f))
        c->cell_v_lp = c->cell_v_lp > 0.f ? c->cell_v_lp + (in->cell_v - c->cell_v_lp) * dt / 2.f : in->cell_v;
    c->accel_lp += (in->accel_up - c->accel_lp) * dt / .2f;
    {
        const float trk = bounded(dt / (.08f + dt), 0.f, 1.f);
        c->touch_rate_lp[0] += (in->rate[0] - c->touch_rate_lp[0]) * trk;
        c->touch_rate_lp[1] += (in->rate[1] - c->touch_rate_lp[1]) * trk;
    }
    /* Earth-frame acceleration, gravity removed, through a 1 Hz low-pass
     * (ArduPilot land_detector.cpp LAND_DETECTOR_ACCEL_LPF_CUTOFF 1 Hz; the
     * same filter feeds its crash check). Without an accelerometer it reads 0. */
    {
        const float k = bounded(dt * 6.2831853f / (1.f + dt * 6.2831853f), 0, 1.f);
        c->accel_ef_lp[0] += (in->accel_ne[0] - c->accel_ef_lp[0]) * k;
        c->accel_ef_lp[1] += (in->accel_ne[1] - c->accel_ef_lp[1]) * k;
        c->accel_ef_lp[2] += (in->accel_up - c->accel_ef_lp[2]) * k;
    }
    /* Time the motors have carried the craft off its rest. */
    if (!c->on_ground && o->collective > 0.f) c->flying_s += dt; else c->flying_s = 0;
    if (c->on_ground || c->takeoff || (in->height_ok && in->height < c->cfg.ground_height + par(PARAM_NEAR_GROUND)))
        c->flow_wait_s = 0;
    else if (!c->flow_acquired && o->collective > 0.f)
        c->flow_wait_s += dt;
    /* Tumble detection: sustained rate beyond TUMBLE_RATE for TUMBLE_MS while
     * upset (tilt beyond CRASH_TILT or specific force off 1 g by CRASH_ACCEL)
     * cuts motors; a single spike only emits STAGE_EV_RATE_SPIKE. */
    {
        float peak = 0;
        for (unsigned i = 0; i < 3u; ++i) peak = larger(peak, __builtin_fabsf(in->rate[i]));
        if (peak > par(PARAM_TUMBLE_RATE)) {
            if (!c->tumble_s) c->events |= STAGE_EV_RATE_SPIKE;
            c->tumble_s += dt;
        } else c->tumble_s = 0;
        const float up = in->accel_up + GRAVITY;
        const float force = stage_sqrt(in->accel_ne[0] * in->accel_ne[0] + in->accel_ne[1] * in->accel_ne[1] + up * up);
        const bool upset = stage_cos(in->angle[0]) * stage_cos(in->angle[1]) < stage_cos(par(PARAM_CRASH_TILT)) ||
                           __builtin_fabsf(force - GRAVITY) > par(PARAM_CRASH_ACCEL);
        if (!c->preview && o->collective > 0.f && c->tumble_s >= par(PARAM_TUMBLE_MS) && upset) {
            c->events |= STAGE_EV_CRASH;
            stage_end(c, STAGE_CRASHED);
            return STAGE_CRASHED;
        }
    }
    /* Crash checks stop the motors only when the craft is at rest (earth-frame
     * acceleration below CRASH_ACCEL) and past TAKEOFF_GRACE_MS, so a transient
     * in-flight gust does not cut motors. Tumble check is evaluated separately. */
    const float accel_ef2 = c->accel_ef_lp[0] * c->accel_ef_lp[0] + c->accel_ef_lp[1] * c->accel_ef_lp[1] +
                            c->accel_ef_lp[2] * c->accel_ef_lp[2];
    const bool at_rest = accel_ef2 < par(PARAM_CRASH_ACCEL) * par(PARAM_CRASH_ACCEL);
    const bool past_takeoff = c->flying_s >= par(PARAM_TAKEOFF_GRACE_MS);
    /* Crash check (ArduPilot): attitude more than 30 degrees from its target
     * for CRASH_ERR_MS while powered, not resting, at rest and past the take-off. */
    {
        const float er = in->angle[0] - o->roll, ep = in->angle[1] - o->pitch;
        if (stage_param(PARAM_CRASH_ERR_MS) > 0 && !c->preview && !c->on_ground && o->collective > 0.f &&
            at_rest && past_takeoff && er * er + ep * ep > .5236f * .5236f) {
            c->tilt_err_s += dt;
            if (c->tilt_err_s >= par(PARAM_CRASH_ERR_MS)) {
                c->events |= STAGE_EV_CRASH;
                stage_end(c, STAGE_CRASHED);
                return STAGE_CRASHED;
            }
        } else c->tilt_err_s = 0;
    }
    /* Tipped over (PX4 land detector, ArduPilot crash check): powered, not
     * resting, tilt beyond CRASH_TILT for CRASH_MS, at rest and past the
     * take-off -> motors stop. */
    if (!c->preview && !c->on_ground && o->collective > 0.f && at_rest && past_takeoff &&
        stage_cos(in->angle[0]) * stage_cos(in->angle[1]) < stage_cos(par(PARAM_CRASH_TILT))) {
        c->crash_s += dt;
        if (c->crash_s >= par(PARAM_CRASH_MS)) { c->events |= STAGE_EV_CRASH; stage_end(c, STAGE_CRASHED); return STAGE_CRASHED; }
    } else c->crash_s = 0;
    /* Flow divergence guard: detects runaway position error, accelerating
     * overspeed opposing commanded tilt, or flow-vs-accel sign reversal, and
     * latches fallback to height hold until SWA goes down or the run ends. */
    if ((c->mode == STAGE_HOLD || c->mode == STAGE_YAW || moves(c->mode)) && !flow_absent && !in->xy_recovering) {
        const float ex = in->x - c->x_ref, ey = in->y - c->y_ref, far = par(PARAM_FLOW_DIVERGE_MM);
        const float fast = 1.5f * setting(c,STAGE_MOVE,0);
        const float speed = stage_sqrt(in->vx * in->vx + in->vy * in->vy);
        const bool nudging = !moves(c->mode) && (stick(in->forward) != 0.f || stick(in->right) != 0.f);
        const bool runaway = c->holding && ex * ex + ey * ey > far * far;
        const bool losing = !nudging && speed > fast && c->tilt_ax * in->vx + c->tilt_ay * in->vy < 0.f;
        /* (3) the estimator's flow-against-accelerometer test (its window is
         * the confirm time already): see stage_estimate. */
        const bool reversed = in->flow_reversed;
        if (!runaway && !losing && !reversed) c->diverge_s = 0;
        else {
            if (c->diverge_s <= 0.f) c->diverge_v0 = speed;
            c->diverge_s += dt;
            if (reversed || c->diverge_s >= par(PARAM_FLOW_DIVERGE_MS)) {
                if (reversed || runaway || speed > c->diverge_v0 + .05f) {
                    c->flow_diverged = true;
                    c->diverge_cause = reversed ? 3u : runaway ? 1u : 2u;
                    c->events |= STAGE_EV_FLOW_DIVERGE;
                    stage_steptest_abort(c, STAGE_ST_DEGRADE);
                    enter(c, STAGE_HEIGHT, in);
                    c->resume_mode = (enum stage_mode)0;
                    c->reason = STAGE_BAD_FLOW;
                    degrade_update(c, in);
                }
                c->diverge_s = 0; /* the loop was winning (2): look again */
            }
        }
    } else c->diverge_s = 0;
    const bool thrust_limited=o->saturated || o->collective<=.015f;
    *o = (struct stage_output){0};
    steptest_tick(c, in, dt);
    if (flow_mode(c->mode)) {
        if (flow_absent) {
            c->holding = c->braking = c->planned = false;
            c->rest_s = c->plan_zero_s = 0;
            c->vel_d_init = false; c->vel_d_x = c->vel_d_y = 0.f;
            if (!c->on_ground) {
                const float tilt = par(PARAM_CORRECTION_TILT);
                o->roll = tilt * stick(in->right);
                o->pitch = -tilt * stick(in->forward);
                limit_vector(&o->roll, &o->pitch, tilt);
            }
        } else if (!landing_range_only) horizontal(c, in, dt, thrust_limited);
    }
    else {
        /* No flow: the right stick tilts at most a small angle as a gentle
         * drift correction: CORRECTION_TILT in the height stages (and their
         * stepped-thrust level); the hop's own TUNE value (default 3 deg)
         * while the thrust knob flies. The record keeps the raw sticks and
         * this target, so the analyses drop the corrected spans. */
        const float tilt=c->knob_thrust ? setting(c,STAGE_MANUAL,2) : par(PARAM_CORRECTION_TILT);
        o->roll = tilt * stick(in->right);
        o->pitch = -tilt * stick(in->forward);
        limit_vector(&o->roll, &o->pitch, tilt);
    }
    {
        /* The level-frame acceleration this tilt commands (inverse of the
         * rotation in horizontal()), for the divergence test above. */
        const float cy = stage_cos(in->angle[2]), sy = stage_sin(in->angle[2]);
        c->tilt_ax = -cy * o->pitch - sy * o->roll;
        c->tilt_ay = -sy * o->pitch + cy * o->roll;
    }
    if (c->mode >= STAGE_HEIGHT) vertical(c, in, dt, landing_range_only);
    else if (c->loss_ramp) o->collective = in->throttle; /* the ramp's collective (stage_rc_loss) */
    else if (c->knob_thrust) o->collective = stage_knob_thrust(in->throttle);
    else o->collective = stepped(c, in, dt);
    if (!c->active) return c->reason;
    if (c->rc_loss && !c->loss_ramp) {
        /* Engage the descent without a thrust jump. Keep a bounded amount
         * of upward correction available to arrest a fast downward speed. */
        o->collective = bounded(o->collective, c->loss_collective - dt * .5f,
                               c->loss_collective + dt * .5f);
        c->loss_collective = o->collective;
    }
    /* Ground attitude relax: while resting or below ITERM_AIR_THRUST, match
     * the attitude target to the resting slope so the loop does not fight
     * uneven ground before lift-off, then blend back over RELAX_BLEND_MS. */
    {
        const float share = .001f * (float)stage_param(PARAM_ITERM_AIR_THRUST);
        const bool resting = share > 0.f && (c->on_ground || o->collective < share * hover_now(c) ||
            (in->height_ok && in->height < c->cfg.ground_height + par(PARAM_TOUCH_HEIGHT)));
        if (resting) { c->rest_angle[0] = in->angle[0]; c->rest_angle[1] = in->angle[1]; c->relax_blend = 0.f; }
        else if (c->relax_blend < 1.f) c->relax_blend = share > 0.f ? bounded(c->relax_blend + dt / par(PARAM_RELAX_BLEND_MS), 0.f, 1.f) : 1.f;
        if (c->relax_blend < 1.f) {
            o->roll = c->rest_angle[0] + c->relax_blend * (o->roll - c->rest_angle[0]);
            o->pitch = c->rest_angle[1] + c->relax_blend * (o->pitch - c->rest_angle[1]);
        }
    }
    const float level=setting(c,STAGE_MANUAL,0);
    const float rate_max=par(PARAM_ANGLE_RATE_MAX);
    o->target_rate[0] = bounded(level * (o->roll - in->angle[0]), -rate_max, rate_max);
    o->target_rate[1] = bounded(level * (o->pitch - in->angle[1]), -rate_max, rate_max);
    const float yaw = yaw_stick(c->mode) ? stick(in->yaw) : 0.f;
    const float yaw_speed=setting(c,STAGE_YAW,0);
    o->target_rate[2] = yaw_speed * yaw;
    /* In every stage the heading is locked whenever the yaw stick is
     * released (or has no role); resting, or motors stopped at the manual
     * level, re-captures it. */
    {
        const bool rest = c->on_ground || (c->mode < STAGE_HEIGHT && o->collective <= .015f);
        if (rest) c->yaw_ref = in->angle[2];
        if (yaw != 0 || rest) {
            c->heading_hold = false;
            c->yaw_ref = in->angle[2];
        } else {
            if (!c->heading_hold && __builtin_fabsf(in->rate[2]) < par(PARAM_HEADING_CAPTURE)) {
                c->yaw_ref = in->angle[2];
                c->heading_hold = true;
            }
            if (c->heading_hold)
                o->target_rate[2] = bounded(setting(c,STAGE_YAW,1) * short_angle(c->yaw_ref - in->angle[2]), -yaw_speed, yaw_speed);
        }
        o->heading_hold = c->heading_hold;
    }
    o->yaw = c->yaw_ref;
    int16_t corr[3];
    float previous[3];
    /* Hold rate-loop integrals at zero while resting or below ITERM_AIR_THRUST
     * to prevent ground wind-up before lift-off. */
    const float iterm_share = .001f * (float)stage_param(PARAM_ITERM_AIR_THRUST);
    const bool iterm_hold = iterm_share > 0.f && (c->on_ground || o->collective < iterm_share * hover_now(c) ||
        (in->height_ok && in->height < c->cfg.ground_height + par(PARAM_TOUCH_HEIGHT)));
    for (unsigned i = 0; i < 3u; ++i) {
        struct rate_pid_result v;
        if (iterm_hold) c->pid[i].integral = 0.f;
        previous[i] = c->pid[i].integral;
        /* Limit: the rate loop takes at most +-9.99 rad/s (rate_pid's valid
         * range, where it always ran under the old +-500 deg/s gyro); faster
         * rates are left to the tumble check above. */
        if (!rate_pid_update(&c->pid[i], o->target_rate[i], bounded(in->rate[i], -9.99f, 9.99f), dt, &v)) {
            stage_end(c, STAGE_BAD_IMU);
            return c->reason;
        }
        corr[i] = (int16_t)(v.output * 1000.f);
        o->saturated |= v.limited;
        if (iterm_hold) c->pid[i].integral = previous[i] = 0.f; /* nothing carried into the next pass */
    }
    /* Mixer saturation: prioritize roll/pitch authority first and desaturate
     * yaw before scaling roll/pitch; freeze per-axis integrals on saturation. */
    int16_t rp[4], yw[4];
    {
        const int16_t rp_corr[3] = {corr[0], corr[1], 0}, yaw_corr[3] = {0, 0, corr[2]};
        rate_pid_mix(rp_corr, rp);
        rate_pid_mix(yaw_corr, yw);
    }
    int base = (int)(1000.f * o->collective);
    const int collective_max = (int)stage_param(PARAM_COLLECTIVE_MAX), motor_idle = (int)stage_param(PARAM_MOTOR_IDLE);
    if (base > collective_max) base = collective_max;
    const int idle = base < motor_idle ? base : motor_idle;
    const int reserve = base - idle < 1000 - base ? base - idle : 1000 - base;
    int rp_largest = 0;
    for (unsigned i = 0; i < 4u; ++i) {
        const int mag = rp[i] < 0 ? -rp[i] : rp[i];
        if (mag > rp_largest) rp_largest = mag;
    }
    const bool rp_limited = rp_largest > reserve;
    /* Yaw scale num/den: the largest share of yaw every motor still has room for. */
    int yaw_num = 1, yaw_den = 1;
    for (unsigned i = 0; i < 4u; ++i) {
        if (rp_limited) rp[i] = (int16_t)(rp[i] * reserve / rp_largest);
        const int y = yw[i] < 0 ? -yw[i] : yw[i];
        const int room = yw[i] > 0 ? reserve - rp[i] : reserve + rp[i];
        if (y > 0 && room < y && room * yaw_den < y * yaw_num) { yaw_num = room > 0 ? room : 0; yaw_den = y; }
    }
    const bool yaw_limited = yaw_num < yaw_den;
    for (unsigned i = 0; i < 4u; ++i)
        o->motors[i] = (uint16_t)(base + rp[i] + yw[i] * yaw_num / yaw_den);
    if (rp_limited || yaw_limited || base == 0) {
        o->saturated |= rp_limited || yaw_limited;
        for (unsigned i = 0; i < 3u; ++i)
            if (base == 0 || (i < 2u ? rp_limited : yaw_limited)) c->pid[i].integral = base ? previous[i] : 0;
    }
    o->measured_yaw_rate = in->rate[2];
    o->yaw_rate_valid = true;
    return STAGE_OK;
}

/* The receiver is back and valid: after RC_RECOVER_MS of it, a height-based
 * descent hands control back: to the stage it interrupted, or to the height
 * stage when stepped thrust was flying (the link then applies the mode
 * switch: SWA down in step 5 = stepped thrust again). The height
 * is held where it is; the knob acts again only once turned (vertical()). A
 * thrust ramp without height, or the hop, is not reversed. */
static bool rc_recovered(struct stage_controller *c, const struct stage_input *in)
{
    const uint32_t recover_ms = (uint32_t)stage_param(PARAM_RC_RECOVER_MS);
    const bool good = in->rc_ok && within(in->right,-1,1) && within(in->forward,-1,1) &&
        within(in->yaw,-1,1) && within(in->throttle,0,1) && within(in->lift,-1,1) && within(in->height_knob,0,1);
    if (!c->rc_loss || c->loss_ramp || c->loss_mode < STAGE_HEIGHT || !recover_ms || !good) {
        c->rc_back = false;
        return false;
    }
    if (!c->rc_back) { c->rc_back = true; c->rc_back_ms = in->imu_ms; return false; }
    if (in->imu_ms - c->rc_back_ms < recover_ms) return false;
    const enum stage_mode mode = c->loss_mode;
    c->rc_loss = c->rc_back = false;
    c->takeoff = false;
    enter(c, mode, in);
    c->height_ref = in->height_ok ? in->height : c->height_ref;
    c->height_hold = false;
    c->knob_caught = false;
    c->knob_prev = stage_knob_height(c, in->height_knob);
    c->vertical_pickup = stick(in->lift) != 0.f;
    c->reason = STAGE_OK;
    return true;
}

enum stage_result stage_rc_loss(struct stage_controller *c, const struct stage_input *in)
{
    if (!c->active) return STAGE_INACTIVE;
    if (!imu_valid(in)) {
        stage_end(c, STAGE_BAD_IMU);
        return c->reason;
    }
    if (rc_recovered(c, in)) return run(c, in);
    struct stage_input neutral = *in;
    neutral.rc_ok = true;
    neutral.right = neutral.forward = neutral.yaw = neutral.lift = 0;
    neutral.throttle = .5f;
    const bool height_available = ready(STAGE_HEIGHT, &c->cfg, &neutral) == STAGE_OK &&
                                  within(c->cfg.ground_height, RANGE_MIN_DISTANCE_M, .5f);
    if (!c->rc_loss) {
        const bool continue_landing = height_available && c->mode==STAGE_LAND && c->landing_descended;
        if (c->output.collective < .015f && !(continue_landing && c->contact_s>0.f)) {
            stage_end(c, STAGE_BAD_RC);
            return c->reason;
        }
        c->rc_loss = true;
        c->events |= STAGE_EV_RC_LOSS;
        c->rc_back = false;
        /* The hop is not handed back; stepped thrust (pilot or fallback) is
         * handed back as the height stage, the link then applies SWA. */
        c->loss_mode = c->mode == STAGE_MANUAL && !c->knob_thrust ? STAGE_HEIGHT : c->mode;
        c->loss_ms = in->imu_ms;
        c->loss_collective = c->output.collective;
        if (height_available) {
            const float descent_start=c->takeoff_clearance, contact=c->contact_s;
            /* With good flow the descent keeps the position (LAND), else height only. */
            const bool hold_xy = flow_mode(c->mode) && in->xy_ok && !in->xy_recovering &&
                                 within(c->cfg.ground_height, RANGE_MIN_DISTANCE_M, .5f);
            c->takeoff = false;
            enter(c, hold_xy ? STAGE_LAND : STAGE_HEIGHT, &neutral);
            if (continue_landing) {
                /* The vertical approach and unloading observations still
                 * describe this same landing. */
                c->takeoff_clearance=descent_start;
                c->contact_s=contact;
            } else {
                c->takeoff_clearance=in->height_ok ? in->height : 0.f;
                c->contact_s=0;
            }
            const float clearance = in->height - c->cfg.ground_height;
            c->loss_limit_ms = (uint32_t)(1000.f * bounded(clearance / par(PARAM_RC_DESCENT) + 5.f, 5.f, 35.f));
        }
    }
    if (!c->loss_ramp && (!height_available || in->imu_ms - c->loss_ms >= c->loss_limit_ms)) {
        c->loss_ramp = true;
        c->loss_ms = in->imu_ms;
        c->loss_collective = c->output.collective;
        enter(c, STAGE_MANUAL, &neutral);
        c->manual_stick = c->manual_collective = 0;
    }
    if (c->loss_ramp) {
        /* No trustworthy vertical reference remains. Hold the last
         * collective for 200 ms; then smoothly reach zero in 1.5 s. */
        const uint32_t elapsed = in->imu_ms - c->loss_ms;
        const uint32_t hold_ms = (uint32_t)stage_param(PARAM_RC_HOLD_MS), ramp_ms = (uint32_t)stage_param(PARAM_RC_RAMP_MS);
        if (elapsed >= hold_ms + ramp_ms) {
            stage_end(c, STAGE_BAD_RC);
            return c->reason;
        }
        const float fraction = elapsed <= hold_ms ? 1.f : (float)(hold_ms + ramp_ms - elapsed) / (float)ramp_ms;
        neutral.throttle = c->loss_collective * fraction;
    }
    c->reason = STAGE_BAD_RC;
    return run(c, &neutral);
}

enum stage_result stage_update(struct stage_controller *c, const struct stage_input *in)
{
    if (!c->active) return STAGE_INACTIVE;
    if (c->rc_loss || !in->rc_ok || !within(in->right,-1,1) || !within(in->forward,-1,1) ||
        !within(in->yaw,-1,1) || !within(in->throttle,0,1) || !within(in->lift,-1,1) ||
        !within(in->height_knob,0,1)) return stage_rc_loss(c, in);
    return run(c, in);
}

/* Integrate gyro rates across the actual pair of board-timestamped optical
 * reports. MSP carries no shutter timestamp. This aligns MCU receive times
 * without pretending the optical clock and IMU sampling clock share a phase.
 * Channels 0-2 the body rates, 3-4 the band-passed heading-frame velocity
 * (air calibration). */
static float history_channel(const struct stage_gyro_sample *g, unsigned i)
{
    return i < 3u ? g->rate[i] : g->vel[i - 3u];
}
static bool history_mean(const struct stage_estimator *s,uint32_t start,uint32_t end,
                         float *mean,unsigned channels)
{
    const uint32_t length=end-start;
    if(!length || length>150u || s->gyro_count<2u) return false;
    float sum[5]={0};
    uint32_t covered=0;
    unsigned right_index=s->gyro_head;
    /* Normally two to four intervals; the fixed history also covers a
     * delayed FIFO drain. A time outside the actual history is rejected. */
    for(unsigned n=1;n<s->gyro_count;n++) {
        const unsigned left_index=(right_index+STAGE_GYRO_HISTORY-1u)%STAGE_GYRO_HISTORY;
        const struct stage_gyro_sample *left=&s->gyro[left_index],*right=&s->gyro[right_index];
        right_index=left_index;
        if((int32_t)(right->ms-start)<=0) break;
        if((int32_t)(end-left->ms)<=0) continue;
        const uint32_t lo=(int32_t)(left->ms-start)>0 ? left->ms : start;
        const uint32_t hi=(int32_t)(end-right->ms)>0 ? right->ms : end;
        const uint32_t duration=hi-lo;
        const float midpoint=(float)((lo-left->ms)+(hi-left->ms))/(2.f*(right->ms-left->ms));
        for(unsigned i=0;i<channels;i++) {
            const float l=history_channel(left,i), r=history_channel(right,i);
            sum[i]+=duration*(l+midpoint*(r-l));
        }
        covered+=duration;
        if(covered==length) {
            for(unsigned i=0;i<channels;i++) mean[i]=sum[i]/length;
            return true;
        }
    }
    return false;
}
static bool flow_angular_rate(const struct stage_estimator *s,uint32_t start,uint32_t end,
                              float mean[3])
{
    return history_mean(s,start,end,mean,3u);
}

/* v3.5 F1: delayed fused horizontal velocity ring (PX4 EKF2 output-buffer
 * concept). Stores predicted hvx/hvy at each 250 Hz IMU tick while hvalid so
 * optical flow arriving FLOW_DELAY_MS (+ half exposure for integrated MSP)
 * late is compared against the velocity at its actual measurement time. After
 * a fusion correction (dvx, dvy), all stored entries are shifted by the same
 * delta so subsequent delayed frames do not double-count the same innovation. */
static void hvel_push(struct stage_estimator *s, uint32_t ms, float vx, float vy)
{
    if (s->hvel_count && s->hvel[s->hvel_head].ms == ms) {
        s->hvel[s->hvel_head].vx = vx;
        s->hvel[s->hvel_head].vy = vy;
        return;
    }
    s->hvel_head = (uint8_t)((s->hvel_head + 1u) % STAGE_HVEL_HISTORY);
    s->hvel[s->hvel_head] = (struct stage_hvel_sample){ms, vx, vy};
    if (s->hvel_count < STAGE_HVEL_HISTORY) ++s->hvel_count;
}
static bool hvel_at(const struct stage_estimator *s, uint32_t target_ms, float *vx, float *vy)
{
    if (!s->hvel_count) return false;
    unsigned right_idx = s->hvel_head;
    const struct stage_hvel_sample *newest = &s->hvel[right_idx];
    if ((int32_t)(target_ms - newest->ms) >= 0) { *vx = newest->vx; *vy = newest->vy; return true; }
    for (unsigned n = 1u; n < s->hvel_count; ++n) {
        const unsigned left_idx = (right_idx + STAGE_HVEL_HISTORY - 1u) % STAGE_HVEL_HISTORY;
        const struct stage_hvel_sample *left = &s->hvel[left_idx], *right = &s->hvel[right_idx];
        if ((int32_t)(target_ms - left->ms) >= 0) {
            const uint32_t span = right->ms - left->ms;
            const float a = span ? bounded((float)(target_ms - left->ms) / (float)span, 0.f, 1.f) : 0.f;
            *vx = left->vx + a * (right->vx - left->vx);
            *vy = left->vy + a * (right->vy - left->vy);
            return true;
        }
        right_idx = left_idx;
    }
    /* Older than the ring (right after hvalid initialisation): clamp to the
     * earliest recorded velocity rather than the current one. */
    *vx = s->hvel[right_idx].vx;
    *vy = s->hvel[right_idx].vy;
    return true;
}
static void hvel_shift(struct stage_estimator *s, float dvx, float dvy)
{
    unsigned idx = s->hvel_head;
    for (unsigned n = 0; n < s->hvel_count; ++n) {
        s->hvel[idx].vx = bounded(s->hvel[idx].vx + dvx, -5.f, 5.f);
        s->hvel[idx].vy = bounded(s->hvel[idx].vy + dvy, -5.f, 5.f);
        idx = (idx + STAGE_HVEL_HISTORY - 1u) % STAGE_HVEL_HISTORY;
    }
}

/* ---- Sensor fusion ----
 * Vertical: one fixed-gain complementary filter in the style of the INAV
 * position estimator and the classic ArduPilot AP_InertialNav, sized for
 * single precision on the F4. States: height above ground h, climb v,
 * vertical accelerometer bias b and barometer offset p (barometric height
 * minus h: terrain and pressure drift together). The accelerometer predicts
 * at the IMU rate. The range is the main correction: gains 2w and w^2 for
 * w = 1/FUSE_RANGE_TC (a critically damped pair) and w^2/FUSE_BIAS_TC for
 * the bias. The barometer follows p while the range is good, bridges a short
 * range gap and alone holds the height when the range is bad. A second,
 * range-free accelerometer+barometer height (ib_h) tells a stuck range or a
 * terrain step from real motion. Without an accelerometer (accel_valid never
 * set) the round-1 range differentiation is kept unchanged. */

/* Declared only after confirm_s of fault, cleared after clear_s without it. */
static void judge(struct stage_fault *f, bool fault, float dt, float confirm_s, float clear_s)
{
    if (fault) {
        f->good_s = 0;
        if (!f->bad && (f->bad_s += dt) >= confirm_s) { f->bad = true; f->bad_s = 0; }
    } else {
        f->bad_s = 0;
        if (f->bad && (f->good_s += dt) >= clear_s) { f->bad = false; f->good_s = 0; }
    }
}

static bool finite3(const float v[3], float limit)
{
    for (unsigned i = 0; i < 3u; ++i) if (!within(v[i], -limit, limit)) return false;
    return true;
}

/* Adaptive innovation gates: NOISE_GATE_MULT times the RMS innovation learned
 * during steady hover (floored by RANGE_DISAGREE_MM / BARO_DISAGREE_MM).
 * Samples beyond the active gate are excluded from learning. */
static bool noise_steady(const struct stage_estimator *s)
{
    return s->fuse_s >= 2.f && __builtin_fabsf(s->fusion.v) < .15f && __builtin_fabsf(s->fusion.accel_up) < 1.f;
}
static float noise_gate(float var, float seconds, float floor)
{
    if (seconds < 2.f) return floor;
    return larger(floor, (float)stage_param(PARAM_NOISE_GATE_MULT) * stage_sqrt(var));
}
static void noise_learn(float *var, float *seconds, float e, float dt, float gate)
{
    if (!(dt > 0.f) || !(__builtin_fabsf(e) <= gate)) return;
    if (*seconds < 1e4f) *seconds += dt;
    *var += (e * e - *var) * bounded(dt / (*seconds < 10.f ? *seconds : 10.f), 0, 1.f);
}


/* Tilt-compensated magnetometer heading fusion: corrects slow gyro yaw drift
 * with MAG_TC. Reference strength and alignment are captured above
 * MAG_ALIGN_HEIGHT to avoid near-ground magnetic distortion; below that height
 * the gyro holds heading. */
static void heading(struct stage_estimator *s, const struct stage_observation *obs, uint32_t now,
                    float sr, float cr, float sp, float cp)
{
    struct stage_fusion *f = &s->fusion;
    const int32_t age = (int32_t)(now - obs->mag_ms);
    if (!obs->mag_valid || age > 200 || age < -(int32_t)PID_POWER_IMU_MAX_AGE_MS || !finite3(obs->mag, 1e6f)) {
        f->mag_ok = false;
        return;
    }
    if (s->mag_count && obs->mag_ms == s->mag_seen_ms) return;
    const float dtm = s->mag_count ? bounded(.001f * (float)(obs->mag_ms - s->mag_seen_ms), 0, .2f) : 0.f;
    s->mag_seen_ms = obs->mag_ms;
    const float mx = obs->mag[0], my = obs->mag[1], mz = obs->mag[2];
    const float n = stage_sqrt(mx * mx + my * my + mz * mz);
    if (!(n > 1e-6f)) { f->mag_ok = false; return; }
    s->mag_low = !s->fuse_init || f->h < par(PARAM_MAG_ALIGN_HEIGHT);
    /* Inclination: the angle between the field and earth down (from the
     * attitude, not the accelerometer, which reads the thrust axis in
     * flight). A motor current or steel nearby can turn the field without
     * changing its strength; PX4 checks both (EKF2_MAG_CHECK strength and
     * inclination). Judged against the reference taken with the strength. */
    const float cos_down = bounded((-sp * mx + sr * cp * my + cr * cp * mz) / n, -1.f, 1.f);
    const float inclination = stage_atan2(stage_sqrt(1.f - cos_down * cos_down), cos_down);
    if (s->mag_count < 32u) {
        if (s->mag_low || cr * cp < .966f) { f->mag_ok = false; return; } /* aloft and within 15 deg */
        ++s->mag_count;
        s->mag_ref += (n - s->mag_ref) / (float)s->mag_count;
        s->mag_inc_ref += (inclination - s->mag_inc_ref) / (float)s->mag_count;
        f->mag_ok = false;
        return;
    }
    const float xh = mx * cp + my * sr * sp + mz * cr * sp, yh = my * cr - mz * sr;
    f->mag_heading = stage_atan2(-yh, xh);
    f->mag_ok = !s->mag_low && __builtin_fabsf(n / s->mag_ref - 1.f) <= par(PARAM_MAG_FIELD_TOL) &&
                __builtin_fabsf(inclination - s->mag_inc_ref) <= par(PARAM_MAG_INC_TOL);
    if (!f->mag_ok || cr * cp < par(PARAM_VERTICAL_COS_MIN)) return;
    const float yaw = short_angle(s->yaw_raw + s->yaw_corr);
    if (!s->mag_init) { s->mag_offset = short_angle(f->mag_heading - yaw); s->mag_init = true; return; }
    const float tc = par(PARAM_MAG_TC);
    if (tc <= 0.f) return;
    const float e = bounded(short_angle(short_angle(f->mag_heading - s->mag_offset) - yaw), -.5f, .5f);
    s->yaw_corr = short_angle(s->yaw_corr + e * dtm / tc);
}

/* Range innovation accepted by the gate: the main correction. */
static void range_correct(struct stage_estimator *s, float e, float frame_s, uint32_t now)
{
    struct stage_fusion *f = &s->fusion;
    const float w = 1.f / par(PARAM_FUSE_RANGE_TC), dt = frame_s > .001f ? bounded(frame_s, .005f, .1f) : .02f;
    f->h += bounded(2.f * w * dt, 0, 1.f) * e;
    f->v = bounded(f->v + w * w * dt * e, -10.f, 10.f);
    /* The bias learns from the innovation limited to a quarter of the
     * glitch gate: a range that stops following the craft (stuck, wrong)
     * drags the bias, and with it the range-free track, at most that slowly.
     * (Learning only from innovations below that limit never learned a bias
     * beyond 0.25 * RNG_GLITCH_MM * w^2 = 0.42 m/s^2, 43 mg, well inside the
     * MPU6050 offset tolerance: the filter then settled b/w^2 = 7 cm off the
     * range with a false climb of 2b/w = 0.5 m/s for 0.8 m/s^2, which put a
     * resting craft below the ground (height 0) or, once frames were dropped,
     * ran the height away.) Fast at the start, like an EKF with a large
     * initial bias variance: the time constant grows from FUSE_RANGE_TC to
     * FUSE_BIAS_TC over the first FUSE_BIAS_TC of fusion (gains 2w, w^2,
     * w^3 at the start are a stable third-order observer). */
    const float tr = par(PARAM_FUSE_RANGE_TC), tb = bounded(s->fuse_s, tr, larger(par(PARAM_FUSE_BIAS_TC), tr));
    const float limit = .25f * par(PARAM_RNG_GLITCH_MM);
    f->accel_bias = bounded(f->accel_bias - w * w / tb * dt * bounded(e, -limit, limit), -3.f, 3.f);
    s->range_fused_ms = now;
}

/* One fresh range frame (height already level-compensated). age_s: how old
 * the frame is, the innovation is taken against the height at that time. */
static void range_frame(struct stage_estimator *s, float height, float age_s, uint32_t now)
{
    struct stage_fusion *f = &s->fusion;
    const float glitch = par(PARAM_RNG_GLITCH_MM);
    const bool continuous = s->range_seen_ms && now - s->range_seen_ms <= 150u;
    const float frame_s = continuous ? .001f * (float)(now - s->range_seen_ms) : 0.f;
    const float previous = s->rec_h;
    s->rec_h = height;
    s->range_seen_ms = now;
    if (!s->fuse_init) {
        f->h = height; f->v = 0;
        s->fuse_init = true;
        s->range_fused_ms = now;
        s->stuck_range = height; s->stuck_ib = 0; s->stuck_ib0 = f->v;
        return;
    }
    if (s->range_bad) {
        /* Not fused. Good again only after continuous, self-consistent frames. */
        s->rdis_now = !continuous || __builtin_fabsf(height - previous - f->v * frame_s) > glitch;
        if (s->stuck && __builtin_fabsf(height - s->stuck_range) > .1f * par(PARAM_RANGE_STUCK_MM)) s->stuck = false;
        return;
    }
    const float innov = height - (f->h - f->v * age_s);
    f->range_innov = innov;
    s->rdis_now = false;
    if (__builtin_fabsf(innov) > glitch) {
        /* Glitch gate (ArduPilot SURFTRAK_GLDST/GLSAM): a frame far from the
         * prediction is dropped. The same new level RNG_GLITCH_N times in a
         * row is a terrain step: the height is taken as it is, the climb is
         * kept (no speed spike), and the barometer offset absorbs the step
         * minus any real motion the accelerometer and barometer saw. */
        if (s->glitch_count && __builtin_fabsf(height - s->glitch_height) <= glitch) ++s->glitch_count;
        else { s->glitch_count = 1; s->glitch_height = height; s->glitch_ib = s->ib_h; }
        if (s->glitch_count >= (unsigned)stage_param(PARAM_RNG_GLITCH_N)) {
            const float moved = s->baro_init && !s->baro_timeout.bad ? s->ib_h - s->glitch_ib : 0.f;
            const float jump = height - f->h;
            f->h = height;
            if (s->offset_valid) f->baro_offset -= jump - moved;
            s->glitch_count = 0;
            s->range_fused_ms = now;
            s->stuck_range = height; s->stuck_ib = 0; s->stuck_ib0 = f->v; s->stuck_s = 0;
        } else s->rdis_now = __builtin_fabsf(innov) > noise_gate(s->range_noise_var, s->range_noise_s, par(PARAM_RANGE_DISAGREE_MM));
        return;
    }
    s->glitch_count = 0;
    if (noise_steady(s))
        noise_learn(&s->range_noise_var, &s->range_noise_s, innov, frame_s,
                    noise_gate(s->range_noise_var, s->range_noise_s, par(PARAM_RANGE_DISAGREE_MM)));
    range_correct(s, innov, frame_s, now);
}

/* Range health, once per IMU sample: missing or invalid for HEIGHT_BAD_MS,
 * stuck, or a persistent innovation beyond its gate (RANGE_DISAGREE_MM, or
 * NOISE_GATE_MULT x the measured noise when larger; frames that never settle
 * on a level) make it bad; good again after RANGE_GOOD_MS of
 * continuous, self-consistent frames. Then the height is re-anchored to it
 * and the jump is reported (reset_acc): the controller shifts its target by
 * it, so the craft does not move. */
static void range_health(struct stage_estimator *s, uint32_t now, float dt)
{
    struct stage_fusion *f = &s->fusion;
    const bool seen = s->range_seen_ms && (int32_t)(now - s->range_seen_ms) <= 150;
    const float tenth = .1f * par(PARAM_RANGE_STUCK_MM);
    if (!s->range_bad) {
        /* Missing: no valid frame for HEIGHT_BAD_MS (also never one yet). */
        if (s->range_seen_ms ? (int32_t)(now - s->range_seen_ms) > stage_param(PARAM_HEIGHT_BAD_MS)
                             : (s->range_timeout.bad_s += dt) >= par(PARAM_HEIGHT_BAD_MS)) s->range_timeout.bad = true;
        judge(&s->range_disagree, seen && s->rdis_now, dt, par(PARAM_RANGE_FAULT_MS), 1e9f);
        /* Stuck-range detector: during a sustained commanded climb/descent
         * (after accelerometer bias settles), integrate inertial height; if
         * inertial travel exceeds RANGE_STUCK_MM while range moves < 1/10 of
         * it, mark range stuck and re-anchor height from the inertial track. */
        const bool commanded = __builtin_fabsf(s->climb_cmd) > par(PARAM_HOLD_CAPTURE);
        const bool can = seen && commanded && s->fuse_s >= 2.f * par(PARAM_FUSE_BIAS_TC);
        if (!can || __builtin_fabsf(s->rec_h - s->stuck_range) > tenth) {
            s->stuck_s = 0; s->stuck_ib = 0; s->stuck_ib0 = f->v; s->stuck_range = s->rec_h;
        } else {
            s->stuck_s += dt;
            s->stuck_ib0 = bounded(s->stuck_ib0 + f->accel_up * dt, -10.f, 10.f);
            s->stuck_ib += s->stuck_ib0 * dt;
            if (s->stuck_s >= par(PARAM_RANGE_FAULT_MS) && __builtin_fabsf(s->stuck_ib) > par(PARAM_RANGE_STUCK_MM)) {
                s->stuck = true;
                f->h = s->stuck_range + s->stuck_ib;
                f->v = s->stuck_ib0;
                f->baro_offset = s->zb - f->h;
                s->offset_valid = s->baro_init;
                s->stuck_s = 0; s->stuck_ib = 0; s->stuck_ib0 = f->v; s->stuck_range = s->rec_h;
            }
        }
        s->range_bad = s->range_timeout.bad || s->range_disagree.bad || s->stuck;
        s->range_good_s = 0;
        return;
    }
    if (seen && !s->stuck && !s->rdis_now) s->range_good_s += dt;
    else s->range_good_s = 0;
    if (s->range_good_s < par(PARAM_RANGE_GOOD_MS)) return;
    s->range_bad = s->rdis_now = false;
    s->range_timeout = s->range_disagree = (struct stage_fault){0};
    s->range_good_s = s->stuck_s = 0;
    s->stuck_ib = 0; s->stuck_ib0 = f->v; s->stuck_range = s->rec_h;
    s->glitch_count = 0;
    const float jump = s->rec_h - f->h;
    f->h = s->rec_h;
    if (s->offset_valid) f->baro_offset -= jump; /* the barometer innovation stays */
    f->range_innov = jump;
    s->reset_acc += jump;
    s->range_fused_ms = now;
}

/* Barometer: BMP180 at OSS 3 (gy87.h, ~0.25 m RMS). Relative height uses
 * local hydrostatic linearisation (8430 m scale height) above initial pressure. */
static void baro_update(struct stage_estimator *s, const struct stage_observation *obs, uint32_t now, float dt)
{
    struct stage_fusion *f = &s->fusion;
    const int32_t age = (int32_t)(now - obs->baro_ms);
    const bool fresh = obs->baro_valid && within(obs->pressure_pa, 35000.f, 110000.f) &&
                       age <= 300 && age >= -(int32_t)PID_POWER_IMU_MAX_AGE_MS;
    /* Missing: no fresh sample for HEIGHT_BAD_MS; good again after
     * BARO_GOOD_MS of fresh samples. */
    {
        struct stage_fault *t = &s->baro_timeout;
        if (!t->bad) {
            if (s->baro_init ? (int32_t)(now - s->baro_seen_fresh) > stage_param(PARAM_HEIGHT_BAD_MS)
                             : (t->bad_s += dt) >= par(PARAM_HEIGHT_BAD_MS)) { t->bad = true; t->good_s = 0; }
        } else if (fresh && (t->good_s += dt) >= par(PARAM_BARO_GOOD_MS)) { t->bad = false; t->good_s = 0; }
        else if (!fresh) t->good_s = 0;
    }
    if (fresh) s->baro_seen_fresh = obs->baro_ms;
    if (!fresh || (s->baro_init && obs->baro_ms == s->baro_ms)) return;
    const float dtb = s->baro_init ? bounded(.001f * (float)(obs->baro_ms - s->baro_ms), .005f, .2f) : 0.f;
    s->baro_ms = obs->baro_ms;
    if (!s->baro_init) {
        s->baro_p0 = obs->pressure_pa;
        s->baro_init = true;
        s->ib_h = 0; s->ib_v = s->fuse_init ? f->v : 0.f;
    }
    s->zb = 8430.f * (s->baro_p0 - obs->pressure_pa) / obs->pressure_pa;
    const float wb = 1.f / par(PARAM_FUSE_BARO_TC), kh = bounded(2.f * wb * dtb, 0, 1.f), kv = wb * wb * dtb;
    {
        const float e = s->zb - s->ib_h;
        s->ib_h += kh * e;
        s->ib_v = bounded(s->ib_v + kv * e, -10.f, 10.f);
    }
    if (!s->fuse_init || s->baro_timeout.bad) return;
    if (!s->range_bad) {
        /* Rotor wash below BARO_MIN_HEIGHT: not used. The offset is set once
         * there (resting, motors off) and taken again on the way up. */
        if (f->h < par(PARAM_BARO_MIN_HEIGHT)) {
            if (!s->offset_valid) { f->baro_offset = s->zb - f->h; s->offset_valid = true; }
            return;
        }
        if (!s->offset_valid || now - s->baro_seen_ms > 500u) f->baro_offset = s->zb - f->h;
        s->offset_valid = true;
        s->baro_seen_ms = now;
        const float innov = s->zb - f->h - f->baro_offset;
        f->baro_innov = innov;
        const float clear = par(PARAM_BARO_GOOD_MS);
        const float gate = noise_gate(s->baro_noise_var, s->baro_noise_s, par(PARAM_BARO_DISAGREE_MM));
        if (noise_steady(s)) noise_learn(&s->baro_noise_var, &s->baro_noise_s, innov, dtb, gate);
        judge(&s->baro_disagree, __builtin_fabsf(innov) > gate, dtb, clear, clear * 5.f / 3.f);
        f->baro_offset += innov * bounded(dtb / par(PARAM_FUSE_OFFSET_TC), 0, 1.f);
        if (!s->baro_disagree.bad && (int32_t)(now - s->range_fused_ms) > 200) {
            /* The range is absent for a moment: the barometer bridges with it. */
            const float e = s->zb - f->baro_offset - f->h;
            f->h += kh * e;
            f->v = bounded(f->v + kv * e, -10.f, 10.f);
        }
    } else if (s->offset_valid && !s->baro_disagree.bad) {
        /* Range bad: barometer becomes the height source. Below BARO_MIN_HEIGHT
         * apply BARO_GE_DZ deadzone on negative innovations caused by rotor wash. */
        s->baro_seen_ms = now;
        float e = s->zb - f->baro_offset - f->h;
        if (f->h < par(PARAM_BARO_MIN_HEIGHT) && e < 0.f) e = e + par(PARAM_BARO_GE_DZ) < 0.f ? e + par(PARAM_BARO_GE_DZ) : 0.f;
        f->baro_innov = e;
        f->h += kh * e;
        f->v = bounded(f->v + kv * e, -10.f, 10.f);
        const float tb = larger(par(PARAM_FUSE_BIAS_TC), par(PARAM_FUSE_BARO_TC));
        f->accel_bias = bounded(f->accel_bias - wb * wb / tb * dtb * e, -3.f, 3.f);
    }
}

void stage_estimate_mag_restart(struct stage_estimator *s)
{
    s->mag_count = 0; s->mag_ref = s->mag_inc_ref = 0;
    s->mag_init = false; s->mag_offset = 0;
    s->flow_once = false; s->flow_unseen_s = 0.f;
}

int stage_ground_measure(const struct stage_estimator *s, uint32_t now, int32_t *spread_mm)
{
    const struct stage_ground_probe *g = &s->ground_probe;
    int16_t v[STAGE_GROUND_PROBE];
    unsigned n = 0;
    for (unsigned i = 0; i < g->count; ++i)
        if (now - g->ms[i] <= 1000u) v[n++] = g->mm[i];
    if (n < 25u) return -1; /* half of the 50 Hz second */
    for (unsigned i = 1; i < n; ++i) { /* insertion sort, at most 50 */
        const int16_t x = v[i]; unsigned j = i;
        while (j && v[j - 1u] > x) { v[j] = v[j - 1u]; --j; }
        v[j] = x;
    }
    *spread_mm = v[(3u * n) / 4u] - v[n / 4u];
    return v[n / 2u];
}

/* The estimator restarts (IMU gap); what the main loop and the link wrote
 * into the report (vibration, fault injection) survives. */
static void estimator_clear(struct stage_estimator *s)
{
    const struct stage_fusion keep = s->fusion;
    const uint32_t until = s->inject_until;
    struct stage_flow_air *air = s->air; /* the link's accumulator survives (it pauses, never voids) */
    const struct stage_ground_probe probe = s->ground_probe;
    *s = (struct stage_estimator){0};
    s->air = air;
    s->ground_probe = probe;
    for (unsigned i = 0; i < 3u; ++i) s->fusion.vib[i] = keep.vib[i];
    s->fusion.clip = keep.clip;
    s->fusion.inject = keep.inject;
    s->inject_until = until;
}

/* The UART task may publish one frame AFTER the timestamp of the IMU being
 * evaluated. Keep that frame so the next UART snapshot cannot hide it before
 * the next IMU update. An explicit invalid packet always passes through. */
static void align_observation(struct stage_estimator *s,const struct stage_observation *raw,
                              uint32_t imu_ms,struct stage_observation *obs)
{
    *obs=*raw;
    const int32_t range_lead=(int32_t)(raw->range_ms-imu_ms);
    if (raw->range_valid && within(raw->slant_m,RANGE_MIN_DISTANCE_M,RANGE_MAX_DISTANCE_M) &&
        range_lead>0 && range_lead<=(int32_t)PID_POWER_IMU_MAX_AGE_MS) {
        if (s->pending_range && imu_ms-s->pending.range_ms<=150u) {
            obs->range_ms=s->pending.range_ms;
            obs->slant_m=s->pending.slant_m;
        }
        s->pending.range_ms=raw->range_ms; s->pending.slant_m=raw->slant_m;
        s->pending_range=true;
    } else s->pending_range=false;
    const int32_t flow_lead=(int32_t)(raw->flow_ms-imu_ms);
    if (raw->flow_valid && raw->flow_quality >= stage_param(PARAM_FLOW_QUALITY_MIN) &&
        flow_lead>0 && flow_lead<=(int32_t)PID_POWER_IMU_MAX_AGE_MS) {
        if (s->pending_flow && imu_ms-s->pending.flow_ms<=150u) {
            obs->flow_ms=s->pending.flow_ms; obs->flow_sequence=s->pending.flow_sequence;
            obs->have_flow_sequence=s->pending.have_flow_sequence;
            obs->flow_time_uncertain=s->pending.flow_time_uncertain;
            obs->raw_x=s->pending.raw_x; obs->raw_y=s->pending.raw_y;
        }
        s->pending.flow_ms=raw->flow_ms; s->pending.flow_sequence=raw->flow_sequence;
        s->pending.have_flow_sequence=raw->have_flow_sequence;
        s->pending.flow_time_uncertain=raw->flow_time_uncertain;
        s->pending.raw_x=raw->raw_x; s->pending.raw_y=raw->raw_y;
        s->pending_flow=true;
    } else s->pending_flow=false;
}

/* Air calibration of the flow (stage_flow_cal.h): one window per flow batch,
 * as the rotation calibration forms them (frames sharing an arrival stamp are
 * one exposure group; a new stamp closes the previous group's window). Per
 * candidate delay, the motion the flow should see over the window, as angles
 * of the rotation calibration (a: pitch, b: minus roll), from the estimator's
 * flow model (the velocity lines of the flow branch below, solved for the
 * flow): rotation times (1 + down offset / height), the yaw's lever arm
 * (OFFSET), and the translation from the band-passed accelerometer velocity,
 * over the line-of-sight distance. Without the lever arm a 30 mm offset at
 * 0.6 m biases the scale by 5 %; without the translation a 1 Hz rocking at
 * 0.6 m shows 40 % less motion (g / (w^2 h)). */
/* v3.3: the distance the flow is scaled by, with the measured range offset
 * (parameter 127) added; the height loops keep the range as read. */
static float flow_distance(const struct stage_estimator *s)
{
    const float d = s->slant + .001f * (float)stage_param(PARAM_FLOW_RANGE_OFFSET);
    return d > FLOW_MIN_DISTANCE_M * .5f ? d : s->slant;
}

static void air_close(struct stage_estimator *s, const struct stage_flow_config *cfg, struct stage_flow_air *a,
                      uint32_t now)
{
    const uint32_t length = a->group_ms - a->group_start;
    const float h = flow_distance(s);
    if (length < 5u || length > 100u) { ++a->skipped; a->reason = CAL_GAP; return; }
    if (!s->height_valid || !within(h, FLOW_MIN_DISTANCE_M, par(PARAM_FLOW_MAX_HEIGHT))) { ++a->skipped; a->reason = CAL_RANGE; return; }
    struct stage_cal_air_window w = {.u = a->u, .v = a->v, .seconds = .001f * (float)length};
    const float lever = 1.f + cfg->offset_down / h;
    for (unsigned d = 0; d < CAL_ROT_DELAYS; ++d) {
        const uint32_t shift = d * CAL_ROT_DELAY_STEP;
        float m[5];
        if (!history_mean(s, a->group_start - shift, a->group_ms - shift, m, 5u)) { ++a->skipped; a->reason = CAL_IMU; return; }
        const float pitch = m[1] * w.seconds, roll = m[0] * w.seconds, yaw = m[2] * w.seconds;
        const float fwd = m[3] * w.seconds / h, right = m[4] * w.seconds / h;
        float af_m = pitch * lever - yaw * cfg->offset_right / h + fwd;
        float br_m = -roll * lever + yaw * cfg->offset_forward / h + right;
        const float psi_m = par(PARAM_FLOW_YAW_MRAD);
        if (psi_m != 0.f) {
            const float cp_m = stage_cos(psi_m), sp_m = stage_sin(psi_m);
            const float sa = cp_m * af_m + sp_m * br_m, sb = -sp_m * af_m + cp_m * br_m;
            af_m = sa; br_m = sb;
        }
        w.a[d] = af_m;
        w.b[d] = br_m;
        if (!d) {
            w.rate_a = m[1]; w.rate_b = -m[0]; w.rate_yaw = m[2];
            w.trans_a = fwd; w.trans_b = right;
        }
    }
    stage_cal_air_queue(a, &w, now); /* the link accumulates it (stage_cal_air_drain) */
}
static void air_sample(struct stage_estimator *s, const struct stage_flow_config *cfg,
                       const struct stage_observation *obs, const struct stage_input *in, float vertical_cosine)
{
    struct stage_flow_air *a = s->air;
    if (!a || a->state != CAL_RUNNING) return;
    if (!a->flying) { a->have = false; a->reason = CAL_GROUND; return; }
    const int32_t age = (int32_t)(in->imu_ms - obs->flow_ms);
    if (!obs->flow_valid || obs->flow_quality < stage_param(PARAM_FLOW_QUALITY_MIN) || age < 0 || age > 150) {
        if (!obs->flow_valid || obs->flow_quality < stage_param(PARAM_FLOW_QUALITY_MIN)) a->reason = CAL_FLOW;
        return;
    }
    if (a->have && obs->flow_ms == a->last_ms && obs->flow_sequence == a->last_seq) return; /* seen */
    const bool gap = a->have && obs->have_flow_sequence && obs->flow_sequence != a->last_seq + 1u;
    const bool back = a->have && (int32_t)(obs->flow_ms - a->group_ms) < 0;
    a->last_ms = obs->flow_ms; a->last_seq = obs->flow_sequence;
    if (vertical_cosine < .82f) { a->have = false; a->reason = CAL_TILT; return; } /* 35 deg, as the rotation one */
    if (!a->have || gap || back) {
        /* A frame lost or out of order: the open window is dropped and the
         * next one starts here (a pause, the run continues). */
        if (gap || back) { ++a->skipped; a->reason = CAL_GAP; }
        a->have = true; a->first = true; a->group_ms = obs->flow_ms; a->u = a->v = 0;
        return;
    }
    if (obs->flow_ms != a->group_ms) {
        if (!a->first) air_close(s, cfg, a, in->imu_ms);
        a->first = false;
        a->group_start = a->group_ms; a->group_ms = obs->flow_ms; a->u = a->v = 0;
    }
    /* MSP frames are angles already; rate protocols over the nominal 20.5 ms. */
    const float frame = cfg->integrated ? 1.f : .0205f;
    a->u += obs->raw_x * frame; a->v += obs->raw_y * frame;
}

void stage_estimate(struct stage_estimator *s, const struct stage_flow_config *cfg,
                    const struct stage_observation *raw, struct stage_input *in)
{
    in->height_ok = in->xy_ok = in->baro_aided = in->xy_recovering = in->flow_reversed = false;
    in->health = in->height_source = 0;
    in->height_reset = in->accel_up = 0;
    in->accel_ne[0] = in->accel_ne[1] = 0;
    if (!imu_valid(in)) {
        estimator_clear(s);
        return;
    }
    const uint32_t dt_ms = s->started ? in->imu_ms - s->imu_ms : 0u;
    if (dt_ms > (uint32_t)stage_param(PARAM_IMU_GRACE_MS)) estimator_clear(s);
    const bool new_sample = !s->started || dt_ms;
    /* Heading: the attitude yaw plus the slow magnetometer correction. The
     * main loop may call again for the same IMU sample (one call per flow
     * frame): the correction is applied to the stored yaw once. */
    if (new_sample) { s->yaw_raw = in->angle[2]; s->reset_acc = 0; }
    in->angle[2] = short_angle(s->yaw_raw + s->yaw_corr);
    /* Fault injection (FINJ): the masked sensors read as invalid for 10 s. */
    struct stage_fusion *f = &s->fusion;
    if (f->inject && (int32_t)(in->imu_ms - s->inject_until) >= 0) f->inject = 0;
    struct stage_observation injected = *raw;
    /* Next to the ground (ArduPilot EKF3 on-ground range clearance): a valid
     * range at or below its minimum distance is the resting height, so the
     * fused height starts there and is not left to the accelerometer alone
     * (a craft resting at the 2 cm blind-zone edge read 19-20 mm). */
    if (injected.range_valid && injected.slant_m >= 0.f && injected.slant_m <= RANGE_MIN_DISTANCE_M + .0005f)
        injected.slant_m = within(cfg->ground, RANGE_MIN_DISTANCE_M, .5f) ? cfg->ground : RANGE_MIN_DISTANCE_M;
    if (f->inject & 1u) injected.range_valid = false;
    if (f->inject & 2u) injected.baro_valid = false;
    if (f->inject & 4u) injected.flow_valid = false;
    struct stage_observation aligned;
    align_observation(s,&injected,in->imu_ms,&aligned);
    const struct stage_observation *obs=&aligned;
    const float dt = s->started ? dt_ms * .001f : 0.f;
    if (!s->started || dt_ms) {
        s->gyro_head=(s->gyro_head+1u)%STAGE_GYRO_HISTORY;
        struct stage_gyro_sample *g=&s->gyro[s->gyro_head];
        g->ms=in->imu_ms;
        for(unsigned i=0;i<3;i++) g->rate[i]=in->rate[i];
        g->vel[0]=g->vel[1]=0.f; /* filled below with the accelerometer */
        if(s->gyro_count<STAGE_GYRO_HISTORY) ++s->gyro_count;
    }
    s->started = true;
    s->imu_ms = in->imu_ms;
    s->motion_time += dt;
    const float cr = stage_cos(in->angle[0]), cp = stage_cos(in->angle[1]);
    const float sr = stage_sin(in->angle[0]), sp = stage_sin(in->angle[1]);
    const float cy0 = stage_cos(in->angle[2]), sy0 = stage_sin(in->angle[2]);
    const float vertical_cosine = cr * cp;
    /* Resting range buffer: last second of distinct level-compensated valid
     * range frames before blind-zone substitution for START ground check. */
    if (raw->range_valid && raw->range_ms != s->ground_probe.last_ms && within(raw->slant_m, 0.f, .6f) &&
        vertical_cosine > par(PARAM_VERTICAL_COS_MIN)) {
        struct stage_ground_probe *g = &s->ground_probe;
        g->last_ms = raw->range_ms;
        g->mm[g->head] = (int16_t)(1000.f * raw->slant_m * vertical_cosine + .5f);
        g->ms[g->head] = in->imu_ms;
        g->head = (uint8_t)((g->head + 1u) % STAGE_GROUND_PROBE);
        if (g->count < STAGE_GROUND_PROBE) ++g->count;
    }
    /* Accelerometer (body forward, right, down specific force) into the
     * level frame: earth up, local x (initial forward) and y (right). */
    if (obs->accel_valid && finite3(obs->accel, 160.f)) {
        const float fx = obs->accel[0], fy = obs->accel[1], fz = obs->accel[2];
        const float down = -sp * fx + sr * cp * fy + cr * cp * fz;
        const float fn = cp * cy0 * fx + (sr * sp * cy0 - cr * sy0) * fy + (cr * sp * cy0 + sr * sy0) * fz;
        const float fe = cp * sy0 * fx + (sr * sp * sy0 + cr * cy0) * fy + (cr * sp * sy0 - sr * cy0) * fz;
        in->accel_ne[0] = bounded(fn, -30.f, 30.f);
        in->accel_ne[1] = bounded(fe, -30.f, 30.f);
        if (dt > 0.f) {
            /* Air calibration: the ground velocity the flow sees besides the
             * rotation, from the accelerometer alone (the flow cannot measure
             * its own scale). Heading frame (forward, right), bias removed
             * while known; two first-order stages of 5 s turn the
             * acceleration into a band-passed velocity with low phase lead
             * across the 0.5-2 Hz rocking band while rejecting static bias. */
            const float hf = bounded(fn, -30.f, 30.f) - (s->hvalid ? s->hbx : 0.f);
            const float he = bounded(fe, -30.f, 30.f) - (s->hvalid ? s->hby : 0.f);
            const float af = cy0 * hf + sy0 * he, ar = -sy0 * hf + cy0 * he;
            const float k = bounded(dt / 5.f, 0, 1.f);
            s->air_v1[0] += af * dt - s->air_v1[0] * k; s->air_v1[1] += ar * dt - s->air_v1[1] * k;
            s->air_lp[0] += (s->air_v1[0] - s->air_lp[0]) * k; s->air_lp[1] += (s->air_v1[1] - s->air_lp[1]) * k;
            s->gyro[s->gyro_head].vel[0] = s->air_v1[0] - s->air_lp[0];
            s->gyro[s->gyro_head].vel[1] = s->air_v1[1] - s->air_lp[1];
        }
        if (dt > 0.f || !s->accel_ok) {
            const float up = bounded(-down - GRAVITY, -50.f, 50.f);
            f->accel_up = up - f->accel_bias;
            if (s->fuse_init && dt > 0.f) {
                f->h += f->v * dt + .5f * f->accel_up * dt * dt;
                f->v = bounded(f->v + f->accel_up * dt, -10.f, 10.f);
            }
            if (s->baro_init && dt > 0.f) {
                s->ib_h += s->ib_v * dt + .5f * f->accel_up * dt * dt;
                s->ib_v = bounded(s->ib_v + f->accel_up * dt, -10.f, 10.f);
            }
            if (s->hvalid && dt > 0.f) {
                const float ax = bounded(fn, -30.f, 30.f) - s->hbx, ay = bounded(fe, -30.f, 30.f) - s->hby;
                s->hx += f->hvx * dt + .5f * ax * dt * dt;
                s->hy += f->hvy * dt + .5f * ay * dt * dt;
                f->hvx = bounded(f->hvx + ax * dt, -5.f, 5.f);
                f->hvy = bounded(f->hvy + ay * dt, -5.f, 5.f);
                s->acc_vx += ax * dt; s->acc_vy += ay * dt;
            }
        }
        s->accel_ok = true;
    } else if (s->accel_ok && dt > 0.f && s->fuse_init) {
        /* One sample without the accelerometer: coast on the climb. */
        f->h += f->v * dt;
        if (s->hvalid) { s->hx += f->hvx * dt; s->hy += f->hvy * dt; }
    }
    if (new_sample && s->hvalid) hvel_push(s, in->imu_ms, f->hvx, f->hvy);
    if (new_sample) heading(s, obs, in->imu_ms, sr, cr, sp, cp);
    const int32_t range_age=(int32_t)(in->imu_ms-obs->range_ms);
    if (!s->accel_ok && s->height_valid && in->imu_ms-s->range_ms>150u) s->height_valid=false;
    if (!obs->range_valid || !within(obs->slant_m,RANGE_MIN_DISTANCE_M,RANGE_MAX_DISTANCE_M) || vertical_cosine<=par(PARAM_VERTICAL_COS_MIN) ||
        range_age<-(int32_t)PID_POWER_IMU_MAX_AGE_MS) {
        s->range_anchor=false;
        if (!s->accel_ok) s->height_valid=false;
    } else if (s->accel_ok && range_age>=0 && range_age<=150 && (!s->range_anchor ||
               (int32_t)(obs->range_ms-s->range_base_ms)>0)) {
        range_frame(s, obs->slant_m * vertical_cosine, .001f * (float)range_age, in->imu_ms);
        s->range_ms = obs->range_ms;
        s->range_base_ms = obs->range_ms;
        s->range_anchor = true;
    } else if (!s->accel_ok && range_age>=0 && range_age<=150 && (!s->range_anchor ||
               (int32_t)(obs->range_ms-s->range_base_ms)>0)) {
        const float height = obs->slant_m * vertical_cosine;
        const uint32_t interval = obs->range_ms - s->range_base_ms;
        bool rebase = true;
        if (s->range_anchor && interval >= 5u && interval <= 150u) {
            const float seconds = interval * .001f;
            /* Glitch gate (ArduPilot SURFTRAK_GLDST/GLSAM): a frame that jumps
             * more than RNG_GLITCH_MM from the prediction is dropped and the
             * estimate kept; the same new level RNG_GLITCH_N times in a row is
             * a real step (terrain) and is taken as it is, without a climb
             * spike and without declaring the range invalid. */
            const float glitch = par(PARAM_RNG_GLITCH_MM);
            const float predicted = s->height + s->climb * seconds;
            if (s->height_valid && __builtin_fabsf(height - predicted) > glitch) {
                if (s->glitch_count && __builtin_fabsf(height - s->glitch_height) <= glitch) ++s->glitch_count;
                else { s->glitch_count = 1; s->glitch_height = height; }
                if (s->glitch_count >= (unsigned)stage_param(PARAM_RNG_GLITCH_N)) {
                    s->glitch_count = 0;
                    s->slant=obs->slant_m; s->height=height; s->range_ms=obs->range_ms;
                } else rebase = false;
            } else {
                s->glitch_count = 0;
                const float climb = bounded((height - s->range_base_height) / seconds, -5.f, 5.f);
                s->height_valid = true;
                s->climb += seconds / (par(PARAM_CLIMB_FILTER_MS) + seconds) * (climb - s->climb);
                s->slant=obs->slant_m; s->height=height; s->range_ms=obs->range_ms;
            }
        } else if (!s->range_anchor || interval>150u) s->climb=0;
        /* Do not differentiate clustered UART timestamps. Unlike integrated
         * flow, absolute range can span the skipped frame on the next update. */
        if (rebase && (!s->range_anchor || interval>=5u)) {
            s->range_base_ms=obs->range_ms; s->range_base_height=height; s->range_anchor=true;
        }
    }
    baro_update(s, obs, in->imu_ms, dt);
    uint8_t health = 0;
    if (s->accel_ok) {
        if (dt > 0.f) { range_health(s, in->imu_ms, dt); if (s->fuse_init && s->fuse_s < 1e4f) s->fuse_s += dt; }
        const bool baro_ok = s->baro_init && !s->baro_timeout.bad && !s->baro_disagree.bad && s->offset_valid;
        const bool range_ok = s->fuse_init && !s->range_bad;
        f->source = range_ok ? (baro_ok && in->imu_ms - s->baro_seen_ms <= 500u ? 1u : 2u) : baro_ok ? 3u : 0u;
        if (!f->source && dt > 0.f) f->v -= bounded(dt, 0, 1.f) * f->v; /* nothing corrects: no runaway */
        s->height_valid = f->source != 0;
        s->height = f->h; s->climb = f->v;
        /* Flow needs the distance to the ground the range measures. */
        s->slant = range_ok ? f->h / vertical_cosine : 0.f;
        s->have_range = s->range_seen_ms && in->imu_ms - s->range_seen_ms <= 150u;
        in->height = bounded(f->h, 0.f, RANGE_MAX_DISTANCE_M);
        in->climb = f->v;
        in->height_ok = s->height_valid;
        in->baro_aided = f->source == 1u || f->source == 3u;
        in->height_reset = s->reset_acc;
        in->accel_up = f->accel_up;
        if (!range_ok) health |= STAGE_FH_RANGE_BAD;
        if (s->stuck) health |= STAGE_FH_RANGE_STUCK;
        if (s->range_disagree.bad) health |= STAGE_FH_RANGE_DISAGREE;
    } else {
        /* Fallback when accelerometer fusion is unavailable: range differentiation. */
        f->source = s->height_valid ? 2u : 0u;
        s->have_range=s->height_valid;
        in->height = s->height;
        in->climb = s->climb;
        in->height_ok = s->height_valid;
        f->h = s->height; f->v = s->climb;
        if (!s->height_valid) health |= STAGE_FH_RANGE_BAD;
    }
    if (!s->baro_init || s->baro_timeout.bad || s->baro_disagree.bad) health |= STAGE_FH_BARO_BAD;
    if (s->baro_disagree.bad) health |= STAGE_FH_BARO_DISAGREE;
    if (obs->mag_valid && s->mag_count >= 32u && !f->mag_ok && !s->mag_low) health |= STAGE_FH_MAG_BAD;
    air_sample(s, cfg, obs, in, vertical_cosine);
    const uint32_t accepted_flow_ms = s->flow_ms;
    /* Quality hysteresis (INAV 10/35): below the floor the flow is dropped and
     * comes back only above the resume level, so a quality hovering at the
     * floor does not flip the stage between position and height hold. */
    if (obs->flow_valid) {
        if (obs->flow_quality < stage_param(PARAM_FLOW_QUALITY_MIN)) s->flow_quality_low = true;
        else if (obs->flow_quality >= stage_param(PARAM_FLOW_QUALITY_RESUME)) s->flow_quality_low = false;
    }
    const bool quality_ok=obs->flow_valid && !s->flow_quality_low && obs->flow_quality >= stage_param(PARAM_FLOW_QUALITY_MIN);
    /* Flow needs the range distance: at least its 8 cm minimum, and no more
     * than FLOW_MAX_HEIGHT (PX4 SENS_FLOW_MAXHGT) where its noise and the
     * texture it needs outgrow what the loops were tuned on. */
    const bool flow_range_ok=s->height_valid && s->slant>=FLOW_MIN_DISTANCE_M && s->slant<=par(PARAM_FLOW_MAX_HEIGHT);
    const bool calibrated = cfg->axis_map < 8 &&
        within(cfg->scale, 1.e-9f, 10.f) && within(cfg->offset_forward, -1, 1) &&
        within(cfg->offset_right, -1, 1) && within(cfg->offset_down, -1, 1);
    const int32_t flow_age=(int32_t)(in->imu_ms-obs->flow_ms);
    if (s->xy_valid && in->imu_ms-s->flow_ms>STAGE_FLOW_MAX_AGE_MS) s->xy_valid=false;
    const uint32_t age=in->imu_ms-s->flow_ms;
    const bool restoring=s->flow_recovering;
    const bool gap=obs->flow_transport==STAGE_FLOW_TRANSPORT_GAP;
    const bool empty=obs->flow_transport==STAGE_FLOW_TRANSPORT_EMPTY;
    if (s->flow_recovering && age>STAGE_FLOW_RESYNC_MS) {
        s->flow_recovering=s->xy_valid=false;
    }
    if ((gap || empty) && calibrated && flow_range_ok && s->xy_valid &&
        age<=STAGE_FLOW_RESYNC_MS && (gap ? !s->flow_recovering : s->flow_recovering) &&
        s->vx*s->vx+s->vy*s->vy<=.5f*.5f) {
        /* The last actual estimate may cover a single transport discontinuity
         * at low speed. Keep the original timestamp and position; no
         * integration or extrapolation across the discarded exposure. */
        s->flow_recovering=true;
        s->flow_anchor=s->have_base_sequence=s->pending_flow=false;
        s->flow_decision=STAGE_FLOW_SKIP;
        s->motion_time=0;
    } else if (gap || empty || !quality_ok || !flow_range_ok || !calibrated ||
               flow_age<-(int32_t)PID_POWER_IMU_MAX_AGE_MS) {
        s->flow_recovering=false;
        s->flow_anchor = s->xy_valid = false;
        s->flow_decision=!flow_range_ok?STAGE_FLOW_HEIGHT:!quality_ok?STAGE_FLOW_QUALITY:
                         !calibrated?STAGE_FLOW_CONFIG:STAGE_FLOW_DT;
        s->motion_time=0;
    } else if (flow_age>=0 && flow_age<=150 && (!s->flow_anchor ||
               (int32_t)(obs->flow_ms-s->flow_base_ms)>0 ||
               (obs->flow_ms==s->flow_base_ms && obs->have_flow_sequence && s->have_base_sequence &&
                (int32_t)(obs->flow_sequence-s->flow_base_sequence)>0))) {
        const uint32_t interval = obs->flow_ms - s->flow_base_ms;
        const float seconds = interval * .001f;
        /* The last vector in a batch of MSP displacement packets covers one
         * exposure. Do not divide that single vector by the whole gap. */
        const bool skipped=cfg->integrated && obs->have_flow_sequence && s->have_base_sequence &&
                           obs->flow_sequence-s->flow_base_sequence!=1u;
        float mean[3];
        if (!s->flow_anchor) s->flow_decision=STAGE_FLOW_ANCHOR;
        else if (skipped) s->flow_decision=STAGE_FLOW_SKIP;
        else if (obs->flow_time_uncertain || interval<5u || interval>150u) s->flow_decision=STAGE_FLOW_DT;
        /* The exposure precedes its arrival by FLOW_DELAY_MS (PX4 EKF2_OF_DELAY):
         * the gyro window is shifted back by that much (history covers 256 ms). */
        else if (!flow_angular_rate(s,s->flow_base_ms-(uint32_t)stage_param(PARAM_FLOW_DELAY_MS),
                                    obs->flow_ms-(uint32_t)stage_param(PARAM_FLOW_DELAY_MS),mean)) s->flow_decision=STAGE_FLOW_HISTORY;
        else {
            const float conversion = cfg->scale / (cfg->integrated ? seconds : 1.f);
            float f = (cfg->axis_map & 1u ? obs->raw_y : obs->raw_x) * conversion;
            float r = (cfg->axis_map & 1u ? obs->raw_x : obs->raw_y) * conversion;
            if (cfg->axis_map & 2u) f = -f;
            if (cfg->axis_map & 4u) r = -r;
            r *= par(PARAM_FLOW_RIGHT_SCALE);
            const float max_rate = par(PARAM_FLOW_MAX_RATE);
            if (!within(f, -max_rate, max_rate) || !within(r, -max_rate, max_rate)) {
                /* Beyond what the sensor measures (PX4 SENS_FLOW_MAXR): this
                 * frame only is dropped; the estimate, its age and the
                 * accelerometer bridge are kept (FLOW_BAD_MS of drops = bad). */
                s->flow_decision = STAGE_FLOW_RATE;
                ++s->flow_gate_count;
            } else {
            /* v3.4: rotate out residual sensor mounting yaw (wire id 230)
             * before subtracting body rates and lever-arm velocity. */
            const float psi_flow = par(PARAM_FLOW_YAW_MRAD);
            if (psi_flow != 0.f) {
                const float cy_f = stage_cos(psi_flow), sy_f = stage_sin(psi_flow);
                const float fb = cy_f * f - sy_f * r, rb = sy_f * f + cy_f * r;
                f = fb; r = rb;
            }
            const float p = mean[0], q = mean[1], yaw_rate = mean[2];
            const float d = flow_distance(s);
            /* Camera aligned with body axes after axis remapping. Correct its
             * apparent rotation, then subtract velocity at the sensor lever arm. */
            f = (f - q) * d - q * cfg->offset_down + yaw_rate * cfg->offset_right;
            r = (r + p) * d - yaw_rate * cfg->offset_forward + p * cfg->offset_down;
            const float sp = stage_sin(in->angle[1]), sr = stage_sin(in->angle[0]);
            const float down = (-in->climb + sp * f - sr * cp * r) / vertical_cosine;
            const float level_f = cp * f + sr * sp * r + cr * sp * down;
            const float level_r = cr * r - sr * down;
            const float cy = stage_cos(in->angle[2]), sy = stage_sin(in->angle[2]);
            const float vx = cy * level_f - sy * level_r, vy = sy * level_f + cy * level_r;
            if (within(vx, -5, 5) && within(vy, -5, 5)) {
                /* The velocity before the gap does not describe even one
                 * endpoint of the first fully measured post-gap interval. */
                s->x += seconds * (restoring ? vx : .5f * (s->vx + vx));
                s->y += seconds * (restoring ? vy : .5f * (s->vy + vy));
                s->flow_recovering=false;
                s->vx = vx;
                s->vy = vy;
                const float tau = par(PARAM_FLOW_FILTER_MS);
                if (tau > 0.f && s->xy_valid) {
                    s->fvx += seconds / (tau + seconds) * (vx - s->fvx);
                    s->fvy += seconds / (tau + seconds) * (vy - s->fvy);
                } else { s->fvx = vx; s->fvy = vy; }
                s->xy_valid = true;
                s->flow_ms=obs->flow_ms;
                s->flow_mid_ms = obs->flow_ms - (uint32_t)stage_param(PARAM_FLOW_DELAY_MS) -
                                 (cfg->integrated ? interval / 2u : 0u);
                s->flow_decision=STAGE_FLOW_ACCEPT;
            } else {
                s->xy_valid=false;
                s->flow_decision=STAGE_FLOW_SPEED;
            }
            }
        }
        /* An unaligned exposure only starts the next gyro interval. It
         * cannot refresh the age, velocity or position of a good estimate. */
        s->flow_base_ms=obs->flow_ms; s->flow_base_sequence=obs->flow_sequence;
        s->have_base_sequence=obs->have_flow_sequence;
        s->flow_anchor=true;
        s->motion_time=0;
    }
    if (!s->xy_valid) {
        s->x = s->y = s->vx = s->vy = 0;
        s->flow_recovering=false;
    }
    s->have_flow=s->xy_valid;
    in->xy_ok = s->xy_valid;
    in->xy_recovering = s->flow_recovering;
    in->x = s->x;
    in->y = s->y;
    in->vx = s->xy_valid ? s->fvx : 0.f;
    in->vy = s->xy_valid ? s->fvy : 0.f;
    if (s->accel_ok) {
        /* Horizontal (INAV): the accelerometer carries the velocity between
         * flow frames and across a short loss; each accepted flow velocity
         * corrects it (FLOW_FILTER_MS = 0: taken as it is) and teaches the
         * level-frame accelerometer bias. Lost for FLOW_BAD_MS = bad; valid
         * again for FLOW_GOOD_MS = good. Below the flow's minimum distance
         * (or without the range) it is simply absent at once. */
        bool frame = s->flow_decision == STAGE_FLOW_ACCEPT && s->flow_ms != accepted_flow_ms;
        float ex = 0.f, ey = 0.f;
        if (frame && s->hvalid) {
            /* Delay-aligned and height-adaptive optical-flow innovation gate:
             * compare each flow frame against fused velocity at its exposure
             * midpoint (flow_mid_ms), combining FLOW_GATE_MMS and
             * FLOW_GATE_RATE * d in quadrature. */
            float rvx = f->hvx, rvy = f->hvy;
            (void)hvel_at(s, s->flow_mid_ms, &rvx, &rvy);
            ex = s->vx - rvx; ey = s->vy - rvy;
            const float base_gate = par(PARAM_FLOW_GATE_MMS);
            const float rate_gate = par(PARAM_FLOW_GATE_RATE) * flow_distance(s);
            const float gate = rate_gate > 0.f ? stage_sqrt(base_gate * base_gate + rate_gate * rate_gate) : base_gate;
            if (ex * ex + ey * ey > gate * gate) {
                frame = false;
                s->flow_decision = STAGE_FLOW_GATE;
                s->flow_good_s = 0;
                ++s->flow_gate_count;
            }
        }
        const bool distance = flow_range_ok;
        if (frame) s->flow_seen_ms = in->imu_ms;
        if (s->xy_valid) s->flow_good_s += dt; else s->flow_good_s = 0;
        if (!s->hvalid) {
            if (s->xy_valid && s->flow_good_s >= par(PARAM_FLOW_GOOD_MS)) {
                s->hvalid = true;
                s->flow_once = true;
                f->hvx = s->vx; f->hvy = s->vy;
                s->hx = s->x; s->hy = s->y;
                s->hvel_head = 0; s->hvel_count = 0;
                hvel_push(s, in->imu_ms, f->hvx, f->hvy);
            }
        } else if (!distance || !calibrated || in->imu_ms - s->flow_seen_ms > (uint32_t)stage_param(PARAM_FLOW_BAD_MS)) {
            s->hvalid = false;
        } else if (frame) {
            const float tau = par(PARAM_FLOW_FILTER_MS), frame_s = .02f;
            const float k = tau > 0.f ? frame_s / (tau + frame_s) : 1.f;
            const float tb = par(PARAM_FUSE_BIAS_TC) * (tau > frame_s ? tau / frame_s : 1.f);
            s->hbx = bounded(s->hbx - ex / tb, -2.f, 2.f);
            s->hby = bounded(s->hby - ey / tb, -2.f, 2.f);
            const float dvx = k * ex, dvy = k * ey;
            f->hvx = bounded(f->hvx + dvx, -5.f, 5.f);
            f->hvy = bounded(f->hvy + dvy, -5.f, 5.f);
            hvel_shift(s, dvx, dvy);
            /* Kinematic consistency check (flow vs accelerometer over
             * FLOW_DIVERGE_MS): detects reversed optical-flow sign where
             * velocity deltas oppose each other by > 2 * FLOW_GATE_MMS. */
            const uint8_t newest = (uint8_t)((s->flow_mark_head + 15u) % 16u);
            if (!s->flow_mark_count || in->imu_ms - s->flow_marks[newest].ms >= 100u) {
                s->flow_marks[s->flow_mark_head] = (struct stage_flow_mark){in->imu_ms, s->vx, s->vy, s->acc_vx, s->acc_vy};
                s->flow_mark_head = (uint8_t)((s->flow_mark_head + 1u) % 16u);
                if (s->flow_mark_count < 16u) ++s->flow_mark_count;
            }
            const uint32_t window = (uint32_t)stage_param(PARAM_FLOW_DIVERGE_MS);
            s->flow_reversed = false;
            for (unsigned i = 1; i < s->flow_mark_count; ++i) {
                const struct stage_flow_mark *m = &s->flow_marks[(s->flow_mark_head + 16u - 1u - i) % 16u];
                const uint32_t age = in->imu_ms - m->ms;
                if (age < window) continue;
                const float dfx = s->vx - m->fx, dfy = s->vy - m->fy, dax = s->acc_vx - m->ax, day = s->acc_vy - m->ay;
                const float need = 2.f * par(PARAM_FLOW_GATE_MMS);
                s->flow_reversed = dax * dax + day * day > need * need && dfx * dax + dfy * day < 0.f;
                break;
            }
        }
        if (!s->hvalid) {
            f->hvx = f->hvy = 0; s->hx = s->hy = 0;
            s->hvel_head = 0; s->hvel_count = 0;
            s->flow_mark_count = 0; s->acc_vx = s->acc_vy = 0; s->flow_reversed = false;
        }
        s->have_flow = s->hvalid;
        in->xy_ok = s->hvalid;
        in->xy_recovering = s->hvalid && (s->flow_recovering || !s->xy_valid);
        in->x = s->hx; in->y = s->hy;
        in->vx = f->hvx; in->vy = f->hvy;
        in->flow_reversed = s->hvalid && s->flow_reversed;
        if (!distance || s->hvalid) s->flow_unseen_s = 0.f;
        else s->flow_unseen_s += dt;
        const bool lock_failed = distance && !s->hvalid &&
            (s->flow_once ||
             (!s->xy_valid && s->flow_unseen_s >= par(PARAM_FLOW_BAD_MS)) ||
             s->flow_unseen_s >= par(PARAM_FLOW_GOOD_MS) + par(PARAM_FLOW_LOCK_EXTRA_MS));
        if (lock_failed) health |= STAGE_FH_FLOW_BAD;
    } else {
        f->hvx = in->vx; f->hvy = in->vy;
        if (!flow_range_ok || s->xy_valid) s->flow_unseen_s = 0.f;
        else s->flow_unseen_s += dt;
        if ((s->flow_once || s->flow_unseen_s >= par(PARAM_FLOW_BAD_MS)) && !s->xy_valid && flow_range_ok)
            health |= STAGE_FH_FLOW_BAD;
        if (s->xy_valid) s->flow_once = true;
    }
    f->health = health;
    in->health = health;
    in->height_source = f->source;
}
