#include "pid_trial.h"
#include "pid_archive.h"
#include "serial.h"
#include "motor_dshot.h"
#include "remote_bench.h"
#include "ucos_ii.h"
#include "imu_rate.h"
#include "gy86.h"

enum { MAX_SESSION_MS = 20000u, MAX_POWER_EXPORT_MS = 150000u };
enum trial_phase { IDLE, CAPTURE, POWER, SAVE, RECALL, EXPORT, GYRO_CAPTURE };
static volatile enum trial_phase phase;
static uint16_t trial_id;
static uint8_t selected;
static int16_t target_deci_dps;
static uint32_t issued, first_tick, last_tick, progress_due;
static unsigned used, sent;
static unsigned recall_index, metadata_sent, gyro_sent;
static bool complete;
static bool gyro_only;
static uint8_t start_failure;
static struct rate_pid controller;
/* v2.7 defaults (milli-units): roll/pitch 0.13/0.10/0.003 from the 20 % steel-rig
 * baseline plus an integral term, yaw 0.20/0.05/0. Replaces 1.2/0.35/0.06, which
 * drove the restrained axes into the mixer limits on the bench. */
static uint16_t staged[9] = {130, 100, 3, 130, 100, 3, 200, 50, 0};
volatile int16_t g_pid_mix_preview[4];
/* Rows go to the W25Q128 PID archive while the run is captured; only the board
 * Flash task touches the SPI Flash. One RAM array serves two phases that never
 * overlap:
 *  - capture (CAPTURE/POWER/SAVE): a ring the sensor or motor task fills and
 *    the Flash task drains into the archive stream. 128 rows = 0.51 s at the
 *    fastest record rate (one row per 250 Hz IMU sample), longer than a worst
 *    case 400 ms sector erase;
 *  - export (EXPORT): a window of rows [sent, loaded) that the Flash task
 *    reads back ahead of the Bluetooth task, which never touches SPI.
 * Indices move under the OS critical section, like the phase hand-offs. */
enum { RING_ROWS = 128u };
static struct pid_record_row ring[RING_ROWS];
static unsigned ring_head, ring_count, loaded;
static uint32_t dropped;
/* Producer side: rows generated (stored or dropped); bounds the capture as
 * before. used is the number of rows stored in Flash, which are exported. */
static unsigned produced;
static struct pid_record_row pending; /* powered row waiting for its motor commands */
enum writer_state { WRITER_NONE, WRITER_PENDING, WRITER_OPEN, WRITER_FAILED };
static volatile uint8_t writer;
static enum flash_result writer_result;
static volatile bool reserve_wanted;
static struct rate_pid powered_pid[3];
static float reference[4];
static uint16_t configured_collective, configured_duration;
static int16_t configured_target;
static uint8_t configured_axis, configured_axes, configured_return;
static uint16_t configured_hold = 800u;
static bool configured_gyro, configured_wide;
static uint32_t record_period_ms, next_record_ms;
static uint32_t last_power_imu;
static uint16_t power_commands[4];
static bool power_first, sample_pending;
_Static_assert(sizeof(struct pid_record_row) == REMOTE_PID_ROW_SIZE, "PID transport layout");
static struct pid_record_header record;
static enum flash_result persisted;

bool pid_trial_busy(void) { return phase != IDLE; }

enum pid_gain_change pid_trial_set_gains(unsigned axis, uint16_t kp, uint16_t ki, uint16_t kd)
{
    if (pid_trial_busy() || axis >= 3u || kp > 20000u || ki > 20000u || kd > 20000u)
        return PID_GAINS_REJECTED;
    uint16_t *gain = &staged[3u * axis];
    if (gain[0] == kp && gain[1] == ki && gain[2] == kd) return PID_GAINS_UNCHANGED;
    gain[0] = kp;
    gain[1] = ki;
    gain[2] = kd;
    return PID_GAINS_CHANGED;
}

uint16_t pid_trial_get_gain(unsigned index)
{
    return index < 9u ? staged[index] : UINT16_MAX;
}

static uint16_t prepare_trial(uint8_t axis, int16_t target, bool hold_allowed, uint32_t now)
{
    if (pid_trial_busy() || gyro_trace_busy() || axis >= 3u || (!target && !hold_allowed) ||
        target < -PID_TRIAL_RATE_LIMIT_DECI_DPS ||
        target > PID_TRIAL_RATE_LIMIT_DECI_DPS) return 0;
    if (++trial_id == 0u) ++trial_id;
    selected = axis;
    gyro_only = false;
    target_deci_dps = target;
    issued = now;
    progress_due = now + 400u;
    used = sent = metadata_sent = 0u;
    produced = ring_head = ring_count = loaded = 0u;
    dropped = 0u;
    writer = WRITER_PENDING;
    gyro_sent = 0u;
    complete = false;
    persisted = FLASH_NOT_READY;
    const uint16_t *gain = &staged[3u * axis];
    record = (struct pid_record_header){.started_ms = now, .target = target, .axis = axis,
        .milli_gain = {gain[0], gain[1], gain[2]}};
    controller = (struct rate_pid){.gains = {gain[0] * .001f, gain[1] * .001f, gain[2] * .001f}};
    for (unsigned i = 0; i < 4u; ++i) g_pid_mix_preview[i] = 0;
    return trial_id;
}

uint16_t pid_trial_start(uint8_t axis, int16_t target, uint32_t now)
{
    uint16_t id = prepare_trial(axis, target, false, now);
    if (id) {
        __sync_synchronize();
        phase = CAPTURE;
    }
    return id;
}

uint16_t pid_trial_recall(uint8_t recent, uint32_t now)
{
    if (pid_trial_busy() || recent >= PID_ARCHIVE_SLOTS) return 0;
    if (++trial_id == 0u) ++trial_id;
    gyro_only = false;
    issued = now;
    recall_index = recent;
    used = sent = metadata_sent = 0;
    loaded = 0u;
    writer = WRITER_NONE;
    gyro_sent = 0u;
    complete = false;
    persisted = FLASH_NOT_READY;
    record = (struct pid_record_header){0};
    __sync_synchronize();
    phase = RECALL;
    return trial_id;
}

uint16_t pid_trial_gyro_start(uint8_t axis, uint32_t now)
{
    if (pid_trial_busy() || gyro_trace_busy() || axis >= 3u) return 0;
    if (++trial_id == 0u) ++trial_id;
    issued = now;
    metadata_sent = gyro_sent = 0;
    gyro_only = true;
    gyro_trace_request(axis, now, false);
    __sync_synchronize();
    phase = GYRO_CAPTURE;
    return trial_id;
}

/* Producer side (sensor or motor task). Rows are accepted only while the run
 * captures, so once the Flash task sees SAVE no further row can arrive. */
static void push_row(const struct pid_record_row *row)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    if (phase == CAPTURE || phase == POWER) {
        if (ring_count == RING_ROWS) ++dropped;
        else {
            ring[(ring_head + ring_count) % RING_ROWS] = *row;
            ++ring_count;
        }
    }
    ++produced;
    OS_EXIT_CRITICAL();
}

uint32_t pid_trial_dropped_rows(void) { return dropped; }

/* ---------------------------------------------------------------- Flash task */

static void open_writer(enum flash_result archive_status)
{
    if (writer != WRITER_PENDING) return;
    reserve_wanted = false;
    writer_result = archive_status == FLASH_OK ? pid_archive_stream_begin(record.collective != 0u) : archive_status;
    writer = writer_result == FLASH_OK ? WRITER_OPEN : WRITER_FAILED;
}

/* Move the ring into the archive stream; then at most one erase-ahead. */
static void drain(void)
{
    for (unsigned n = 0; n < RING_ROWS; ++n) {
        struct pid_record_row row;
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const bool have = ring_count != 0u;
        if (have) {
            row = ring[ring_head];
            ring_head = (ring_head + 1u) % RING_ROWS;
            --ring_count;
        }
        OS_EXIT_CRITICAL();
        if (!have) break;
        /* A write error is kept by the stream and reported when it is sealed. */
        if (writer == WRITER_OPEN && pid_archive_stream_append(&row) == FLASH_OK) ++used;
    }
    if (writer == WRITER_OPEN) (void)pid_archive_stream_prepare();
}

/* Read rows ahead of the sender. preload: the Flash task still owns the
 * session (SAVE/RECALL), so no hand-off check is needed yet. */
static void refill(bool preload)
{
    for (;;) {
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const bool open = preload || (phase == EXPORT && !gyro_only);
        const unsigned next = loaded, limit = sent + RING_ROWS, total = used;
        const uint16_t id = trial_id;
        OS_EXIT_CRITICAL();
        if (!open || next >= total || next >= limit) return;
        struct pid_record_row row;
        const bool read = pid_archive_stream_rows(next, 1u, &row) == FLASH_OK;
        OS_ENTER_CRITICAL();
        const bool keep = preload || (phase == EXPORT && trial_id == id && loaded == next);
        if (keep) {
            if (read) {
                ring[next % RING_ROWS] = row;
                loaded = next + 1u;
            } else used = next; /* Unreadable: the export ends before this row. */
        }
        OS_EXIT_CRITICAL();
        if (!keep || !read) return;
    }
}

static void begin_export(void)
{
    loaded = 0u;
    refill(true);
    __sync_synchronize();
    phase = EXPORT;
}

bool pid_trial_flash_service(enum flash_result archive_status)
{
    const enum trial_phase work = phase;
    __sync_synchronize();
    if (work == GYRO_CAPTURE) {
        if (!gyro_trace_busy()) phase = EXPORT;
        return false;
    }
    if (work == IDLE) {
        /* Configured ('U'): erase the next record's first sectors now, so the
         * first rows of the run never wait for an erase. */
        if (reserve_wanted) {
            reserve_wanted = false;
            if (archive_status == FLASH_OK) (void)pid_archive_stream_reserve();
        }
        return false;
    }
    if (work == CAPTURE || work == POWER) {
        open_writer(archive_status);
        drain();
        return true;
    }
    if (work == EXPORT) {
        refill(false);
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const bool low = !gyro_only && phase == EXPORT && loaded < used && loaded - sent < RING_ROWS / 2u;
        OS_EXIT_CRITICAL();
        return low;
    }
    if (work == SAVE) {
        if (produced) open_writer(archive_status);
        else if (writer == WRITER_PENDING) {
            writer = WRITER_NONE;
            reserve_wanted = false; /* the configuration was used by this run */
        }
        drain();
        if (ring_count || gyro_trace_busy()) return true;
        record.count = (uint16_t)used;
        record.complete = complete;
        persisted = archive_status;
        if (archive_status == FLASH_OK) {
            if (writer == WRITER_OPEN && produced)
                persisted = pid_archive_stream_finish(&record, &g_gyro_trace_record, g_gyro_trace_samples);
            else {
                if (writer == WRITER_OPEN) pid_archive_stream_abort();
                persisted = writer == WRITER_FAILED && produced ? writer_result : FLASH_NOT_READY;
            }
        }
        writer = WRITER_NONE;
    } else if (work == RECALL) {
        persisted = archive_status;
        if (archive_status == FLASH_OK) persisted = pid_archive_stream_open(recall_index, &record,
            &g_gyro_trace_record, g_gyro_trace_samples);
        if (persisted == FLASH_OK) {
            used = record.count;
            complete = record.complete;
        }
    } else return false;
    begin_export();
    return false;
}

static int16_t to_permille(float value)
{
    float scaled = value * 1000.0f;
    if (scaled > 32767.0f) scaled = 32767.0f;
    if (scaled < -32767.0f) scaled = -32767.0f;
    return (int16_t)(scaled + (scaled < 0.0f ? -.5f : .5f));
}

/* The sensor task owns capture. It publishes the buffer before export starts. */
void pid_trial_read_gyro(const int16_t gyro[3], const float gyro_bias[3], bool bias_ready, uint32_t now)
{
    if (phase != CAPTURE || !bias_ready) return;
    if (!produced) first_tick = now;
    const uint32_t elapsed = now - first_tick;
    const uint32_t interval = produced ? now - last_tick : 20u;
    if (interval > 60u || elapsed > PID_TRIAL_MS || produced == PID_ARCHIVE_SAMPLES) {
        complete = interval <= 60u && elapsed > PID_TRIAL_MS;
        __sync_synchronize();
        phase = SAVE;
        return;
    }
    if (produced && interval < 18u) return;
    last_tick = now;
    float rate[3];
    for (unsigned axis = 0; axis < 3u; ++axis)
        rate[axis] = (gyro[axis] - gyro_bias[axis]) * ((axis == 0u ? 1.0f : -1.0f) / MPU6050_GYRO_LSB_PER_DPS);
    const float measured = rate[selected];
    const float radians = .01745329252f;
    struct rate_pid_result value;
    if (!rate_pid_update(&controller, target_deci_dps * (.1f * radians), measured * radians,
                         interval * .001f, &value)) {
        __sync_synchronize();
        phase = SAVE;
        return;
    }
    struct pid_record_row row = {.ms = (uint16_t)elapsed, .rate = (int16_t)(measured * 10.0f),
        .output = to_permille(value.output), .p = to_permille(value.p), .i = to_permille(value.i),
        .d = to_permille(value.d), .limited = value.limited};
    for (unsigned axis = 0, other = 0; axis < 3u; ++axis)
        if (axis != selected) row.other_rate[other++] = (int16_t)(rate[axis] * 10.0f);
    int16_t correction[3] = {0}, motors[4];
    correction[selected] = row.output;
    rate_pid_mix(correction, motors);
    for (unsigned i = 0; i < 4u; ++i) g_pid_mix_preview[i] = motors[i];
    push_row(&row);
    if (elapsed == PID_TRIAL_MS) {
        complete = true;
        __sync_synchronize();
        phase = SAVE;
    }
}

bool pid_trial_power_config(uint8_t axis_options, int16_t target, uint16_t collective, uint16_t duration_ms)
{
    const uint8_t axis = axis_options & 3u;
    if (pid_trial_busy() || axis_options > 63u || axis >= 3u ||
        ((axis_options & PID_POWER_GYRO_WIDE) && !(axis_options & PID_POWER_GYRO_TRACE)) ||
        target < -PID_TRIAL_RATE_LIMIT_DECI_DPS ||
        target > PID_TRIAL_RATE_LIMIT_DECI_DPS || !collective || collective > 990u ||
        duration_ms < 5000u || duration_ms > 60000u) return false;
    configured_axis = axis;
    configured_axes = axis_options & PID_POWER_SINGLE_AXIS ? (uint8_t)(1u << axis) : 7u;
    configured_return = (axis_options & PID_POWER_BRAKE_THEN_CENTER) != 0u;
    configured_gyro = (axis_options & PID_POWER_GYRO_TRACE) != 0u;
    configured_wide = (axis_options & PID_POWER_GYRO_WIDE) != 0u;
    configured_hold = 800u;
    configured_target = target;
    configured_collective = collective;
    configured_duration = duration_ms;
    reserve_wanted = true;
    return true;
}

bool pid_trial_power_active(void) { return phase == POWER; }
void pid_trial_power_clear_config(void) { configured_collective = 0; }

struct remote_message pid_trial_power_setting(struct remote_message request)
{
    struct remote_message reply = {.kind = 'e'};
    if (pid_trial_busy()) return reply;
    if (request.value == PID_POWER_QUERY && !request.token && !request.stamp) {
        reply = (struct remote_message){.kind = 'u', .value = PID_POWER_QUERY};
        if (configured_collective) {
            reply.value = configured_axis | (configured_axes == 7u ? 0u : PID_POWER_SINGLE_AXIS) |
                          (configured_return ? PID_POWER_BRAKE_THEN_CENTER : 0u) |
                          (configured_gyro ? PID_POWER_GYRO_TRACE : 0u) |
                          (configured_wide ? PID_POWER_GYRO_WIDE : 0u);
            reply.token = configured_collective | (uint32_t)(configured_duration / 1000u) << 16;
            reply.stamp = (uint16_t)configured_target;
        }
        return reply;
    }
    pid_trial_power_clear_config();
    if (request.value == PID_POWER_CLEAR && !request.token && !request.stamp)
        return (struct remote_message){.kind = 'u', .value = PID_POWER_CLEAR};
    const uint16_t seconds = (uint16_t)(request.token >> 16);
    if (seconds >= 5u && seconds <= 60u &&
        pid_trial_power_config(request.value, (int16_t)request.stamp, (uint16_t)request.token, seconds * 1000u)) {
        reply = request;
        reply.kind = 'u';
    }
    return reply;
}

struct remote_message pid_trial_hold_setting(struct remote_message request)
{
    struct remote_message reply = {.kind = 'e'};
    if (pid_trial_busy() || request.stamp || request.value > 1u) return reply;
    if (request.value) {
        if (!configured_collective || request.token < PID_HOLD_MIN_MS || request.token > PID_HOLD_MAX_MS ||
            request.token % 10u || configured_duration < 1300u + request.token + 1200u) return reply;
        configured_hold = (uint16_t)request.token;
    } else if (request.token) return reply;
    return (struct remote_message){'t', request.value, configured_hold, 0};
}

uint16_t pid_trial_power_start(const struct pid_imu *imu, uint16_t vin, uint32_t now)
{
    const uint16_t collective = configured_collective;
    pid_trial_power_clear_config();
    start_failure=REMOTE_START_CONFIG;
    if (!collective) return 0;
    start_failure=REMOTE_IMU_LOST;
    if (!imu->valid || now - imu->tick > PID_POWER_IMU_MAX_AGE_MS) return 0;
    const float tilt_cos = 1.0f - 2.0f * (imu->q[1] * imu->q[1] + imu->q[2] * imu->q[2]);
    start_failure=REMOTE_START_TILT;
    if (!(tilt_cos > .94f)) return 0;
    start_failure=REMOTE_START_MOVING;
    for (unsigned i = 0; i < 3; ++i)
        if (!(imu->radians[i] > -.15f && imu->radians[i] < .15f)) return 0;
    uint16_t id = prepare_trial(configured_axis, configured_target, true, now);
    start_failure=REMOTE_START_CONFIG;
    if (!id) return 0;
    record.collective = collective;
    record.duration_ms = configured_duration;
    record.vin_mv = vin;
    record.closed_loop_axes = configured_axes;
    record.stop_info_version=1u;
    record.stop_rotation_cos_q15=32767u;
    record.return_profile = PID_PROFILE_GUARD_INFO | configured_return | (configured_hold == 800u ? 0u : (configured_hold / 10u) << 1) |
                            (configured_gyro ? PID_PROFILE_GYRO_TRACE : 0u) |
                            (configured_wide ? PID_PROFILE_GYRO_WIDE : 0u);
    /* One observed sample per time bucket, with room for the full trial.
       A late sample must not postpone all subsequent sampling deadlines. */
    const unsigned capacity = configured_gyro ? 1801u : PID_ARCHIVE_POWER_SAMPLES;
    record_period_ms = (configured_duration + capacity - 2u) / (capacity - 1u);
    next_record_ms = 0u;
    for (unsigned i = 0; i < 9; ++i) record.all_gains[i] = staged[i];
    for (unsigned i = 0; i < 3; ++i) {
        const uint16_t *gains = &staged[i * 3u];
        powered_pid[i] = (struct rate_pid){.gains = {gains[0] * .001f, gains[1] * .001f, gains[2] * .001f}};
    }
    for (unsigned i = 0; i < 4; ++i) {
        reference[i] = imu->q[i];
        power_commands[i] = 0;
    }
    power_first = true;
    sample_pending = false;
    if (configured_gyro)
        gyro_trace_request(selected, now + PID_POWER_RAMP_MS + PID_POWER_STEP_MS + configured_hold - 1000u,configured_wide);
    __sync_synchronize();
    phase = POWER;
    start_failure=REMOTE_SAFE;
    return id;
}

uint8_t pid_trial_start_failure(void) { return start_failure; }

struct remote_message pid_trial_start_request(struct remote_bench *bench,struct remote_message request,
    const struct pid_imu *imu,uint16_t vin,uint32_t now,enum remote_stop_reason guard,bool ch8_allowed)
{
    struct remote_message reply={.kind='e',.value=REMOTE_START_TOKEN};
    if (request.kind!='N' || request.value || request.stamp || !request.token ||
        request.token!=bench->token || !bench->armed) {
        if (bench->reason!=REMOTE_SAFE) reply.value=(uint8_t)bench->reason;
    } else if (!ch8_allowed) reply.value=REMOTE_RC_STOP;
    else if (guard!=REMOTE_SAFE) reply.value=(uint8_t)guard;
    else if (!bench->received_heartbeat) reply.value=REMOTE_START_HEARTBEAT;
    else {
        const uint16_t id=pid_trial_power_start(imu,vin,now);
        if (id) reply=(struct remote_message){'n',0,id,0};
        else {
            reply.value=start_failure;
            remote_bench_stop(bench,REMOTE_SAFE);
        }
    }
    return reply;
}

void pid_trial_power_stop(enum remote_stop_reason reason)
{
    if (gyro_only) gyro_trace_cancel();
    if (phase != POWER) return;
    sample_pending = false;
    if (record.return_profile & PID_PROFILE_GYRO_TRACE) gyro_trace_cancel();
    record.stop_reason = (uint8_t)reason;
    complete = reason == REMOTE_RUN_LIMIT;
    __sync_synchronize();
    phase = SAVE;
}

void pid_trial_stop_observation(uint32_t power_age,uint32_t flags,uint32_t vin,uint32_t dshot_errors)
{
    if (phase!=POWER) return;
    record.stop_power_age_ms=power_age;
    record.stop_power_flags=(uint16_t)flags;
    record.stop_vin_mv=(uint16_t)(vin>65535u?65535u:vin);
    record.stop_dshot_errors=dshot_errors;
}

enum remote_stop_reason pid_trial_power_tick(const struct pid_imu *imu, uint32_t now, uint16_t commands[4])
{
    if (!imu->valid || now - imu->tick > PID_POWER_IMU_MAX_AGE_MS) return REMOTE_IMU_LOST;
    const uint32_t elapsed = now - issued;
    if (elapsed >= record.duration_ms) return REMOTE_RUN_LIMIT;
    if (!power_first && imu->tick == last_power_imu) {
        for (unsigned i = 0; i < 4; ++i) commands[i] = power_commands[i];
        return REMOTE_SAFE;
    }
    const uint32_t interval = power_first ? IMU_PERIOD_MS : imu->tick - last_power_imu;
    if (interval > PID_POWER_IMU_MAX_AGE_MS) return REMOTE_IMU_LOST;
    /* Two reads stamped within a millisecond (a catch-up read next to an edge
     * read) carry one sensor period at most: keep the previous output. */
    if (interval < 2u) {
        for (unsigned i = 0; i < 4; ++i) commands[i] = power_commands[i];
        return REMOTE_SAFE;
    }
    power_first = false;
    last_power_imu = imu->tick;
    const float w = imu->q[0], x = imu->q[1], y = imu->q[2], z = imu->q[3];
    const float rw = reference[0], rx = reference[1], ry = reference[2], rz = reference[3];
    const float scalar = w*rw + x*rx + y*ry + z*rz;
    const float magnitude=scalar>=0?scalar:-scalar;
    record.stop_rotation_cos_q15=magnitude>=0.f && magnitude<=1.0001f ?
        (uint16_t)((magnitude>1.f?1.f:magnitude)*32767.f+.5f):UINT16_MAX;
    /* dot(q,reference)=cos(rotation/2), not cos(rotation). Steel permits
     * 45 degrees on the selected axis; its two restrained axes stay bounded.
     * Gimbal keeps its existing 30 degree relative-rotation envelope. */
    const bool single_axis=record.closed_loop_axes==(1u<<selected);
    /* On the steel rig a roll or pitch test has yaw clamped by the fixture, so the
     * estimator's yaw (six-axis, unobservable, drifts with gyro bias) must not
     * count toward the envelope: those runs check tilt only (below). */
    const bool tilt_only=single_axis && selected<2u;
    const float scalar_limit=single_axis?.92387953f:.96592583f;
    if (!tilt_only && !(scalar>scalar_limit || scalar < -scalar_limit)) return REMOTE_POSE_LIMIT;
    /* Error quaternion in sensor body axes. Pitch/yaw use the same signs as the preview. */
    const float sign = scalar >= 0.0f ? 1.0f : -1.0f;
    const float error[] = {sign * (w*rx - x*rw - y*rz + z*ry),
                          -sign * (w*ry + x*rz - y*rw - z*rx),
                          -sign * (w*rz - x*ry + y*rx - z*rw)};
    if (single_axis) {
        float off_axis=0;
        for (unsigned axis=0;axis<3u;++axis)
            if (axis!=selected && !(tilt_only && axis==2u)) off_axis+=error[axis]*error[axis];
        if (!(off_axis<.01703709f)) return REMOTE_POSE_LIMIT; /* sin(15 deg/2)^2 */
        if (tilt_only && !(error[0]*error[0]+error[1]*error[1]<.14644661f))
            return REMOTE_POSE_LIMIT; /* 45 degrees of tilt: sin(22.5 deg)^2 */
    }
    struct rate_pid_result values[3];
    float selected_desire = 0;
    float previous_integral[3];
    int16_t correction[3] = {0}, mix[4];
    const unsigned step_end = PID_POWER_RAMP_MS + PID_POWER_STEP_MS + pid_profile_hold_ms(record.return_profile);
    /* Target 0 is an attitude-hold run: the angle loop owns the whole trial. */
    const bool rate_step = target_deci_dps != 0;
    const bool step = rate_step && elapsed >= PID_POWER_RAMP_MS + PID_POWER_STEP_MS && elapsed < step_end;
    for (unsigned axis = 0; axis < 3; ++axis) {
        previous_integral[axis] = powered_pid[axis].integral;
        if (!(record.closed_loop_axes & (1u << axis))) {
            /* Keep the same gyro health check on the mechanically restrained axes. */
            if (!(imu->radians[axis] >= -10.0f && imu->radians[axis] <= 10.0f))
                return REMOTE_IMU_LOST;
            continue;
        }
        /* error ~ sin(angle/2), so 2*level*error ~ level*angle. PID_BENCH_LEVEL_GAIN
         * and PID_BENCH_RATE_LIMIT match the hop stage defaults so a bench result
         * carries over to the first free flight. */
        float desire = 2.0f * PID_BENCH_LEVEL_GAIN * error[axis];
        if (desire > PID_BENCH_RATE_LIMIT) desire = PID_BENCH_RATE_LIMIT;
        if (desire < -PID_BENCH_RATE_LIMIT) desire = -PID_BENCH_RATE_LIMIT;
        if (axis == selected) {
            if (step) desire = target_deci_dps * (.001745329252f);
            else if (rate_step && (record.return_profile & 1u) && elapsed >= step_end) {
                const unsigned since_release = elapsed - step_end;
                if (since_release < PID_POWER_ZERO_RATE_MS) desire = 0;
                else if (since_release < PID_POWER_ZERO_RATE_MS + PID_POWER_BLEND_MS)
                    desire *= (since_release - PID_POWER_ZERO_RATE_MS) / (float)PID_POWER_BLEND_MS;
            }
            selected_desire = desire;
        }
        if (!rate_pid_update(&powered_pid[axis], desire, imu->radians[axis], interval * .001f, &values[axis]))
            return REMOTE_IMU_LOST;
        correction[axis] = to_permille(values[axis].output);
    }
    rate_pid_mix(correction, mix);
    const unsigned full = DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE;
    unsigned base = record.collective * full / 1000u;
    if (elapsed < PID_POWER_RAMP_MS) base = base * elapsed / PID_POWER_RAMP_MS;
    int reserve = (int)(base < full - base ? base : full - base);
    if (reserve > 300) reserve = 300;
    int largest = 0;
    for (unsigned i = 0; i < 4; ++i) {
        const int magnitude = mix[i] >= 0 ? mix[i] : -mix[i];
        if (magnitude > largest) largest = magnitude;
    }
    const bool mix_limited = largest * (int)full > reserve * 1000;
    for (unsigned i = 0; i < 4; ++i) {
        const int delta = mix_limited ? mix[i] * reserve / largest : mix[i] * (int)full / 1000;
        commands[i] = power_commands[i] = (uint16_t)((int)DSHOT_MIN_THROTTLE + (int)base + delta);
    }
    if (mix_limited || elapsed < PID_POWER_RAMP_MS)
        for (unsigned i = 0; i < 3; ++i) powered_pid[i].integral = previous_integral[i];
    if (elapsed >= next_record_ms && produced < PID_ARCHIVE_POWER_SAMPLES) {
        next_record_ms = (elapsed / record_period_ms + 1u) * record_period_ms;
        const struct rate_pid_result value = values[selected];
        struct pid_record_row row = {.ms = (uint16_t)elapsed, .output = to_permille(value.output),
            .rate = (int16_t)(imu->radians[selected] * 572.9578f), .p = to_permille(value.p),
            .i = to_permille(value.i), .d = to_permille(value.d),
            .limited = (value.limited ? PID_LIMIT_ANY | PID_LIMIT_SELECTED : 0u) |
                       (mix_limited ? PID_LIMIT_ANY | PID_LIMIT_MIXER : 0u)};
        for (unsigned axis = 0, other = 0; axis < 3u; ++axis)
            if (axis != selected) row.other_rate[other++] = (int16_t)(imu->radians[axis] * 572.9578f);
        const float e = error[selected];
        row.angle = (int16_t)(-1145.9156f * e * (1.0f + e * e / 6.0f));
        row.desired = (int16_t)(selected_desire * 572.9578f);
        pending = row;
        sample_pending = true;
    }
    return REMOTE_SAFE;
}

void pid_trial_power_applied(const volatile uint16_t commands[4])
{
    if (!sample_pending || phase != POWER) return;
    uint64_t packed = 0;
    for (unsigned i = 0; i < 4; ++i) packed |= (uint64_t)commands[i] << (11u * i);
    for (unsigned i = 0; i < 6; ++i) pending.motors[i] = (uint8_t)(packed >> (8u * i));
    push_row(&pending);
    sample_pending = false;
}

static void send_gyro_rows(uint8_t buffer[REMOTE_PID_FRAME_SIZE])
{
    uint8_t raw[REMOTE_PID_ROW_SIZE] = {0};
    unsigned count = g_gyro_trace_record.count - gyro_sent;
    if (count > 12u) count = 12u;
    raw[0] = (uint8_t)gyro_sent; raw[1] = (uint8_t)(gyro_sent >> 8); raw[2] = (uint8_t)count;
    for (unsigned i = 0; i < count; ++i) {
        const uint16_t value = (uint16_t)g_gyro_trace_samples[gyro_sent + i];
        raw[4u + 2u*i] = (uint8_t)value; raw[5u + 2u*i] = (uint8_t)(value >> 8);
    }
    remote_pid_encode(buffer, (uint16_t)(0x8000u | gyro_sent), trial_id, raw);
    if (serial_write_preview((const char *)buffer, REMOTE_PID_FRAME_SIZE)) gyro_sent += count;
}

void pid_trial_send(uint32_t now)
{
    if (phase == IDLE || phase == POWER) return;
    uint8_t buffer[REMOTE_PID_FRAME_SIZE];
    _Static_assert(3u * REMOTE_FRAME_SIZE <= REMOTE_PID_FRAME_SIZE, "Legacy export frame buffer");
    /* Never delay safety or sensor work while waiting for a receiver. */
    if (phase == CAPTURE && now - issued < PID_TRIAL_MS + 600u) {
        if ((int32_t)(now - progress_due) >= 0) {
            remote_frame_encode(buffer, (struct remote_message){'p', 0, trial_id, (uint16_t)(now - issued)});
            if (serial_write_preview((const char *)buffer, REMOTE_FRAME_SIZE)) progress_due = now + 400u;
        }
        return;
    }
    if (phase == CAPTURE) {
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        if (phase == CAPTURE) phase = SAVE;
        OS_EXIT_CRITICAL();
    }
    if (phase != EXPORT) return;
    if (gyro_only) {
        if (now - issued > MAX_SESSION_MS) { phase = IDLE; return; }
        const struct remote_message metadata[] = {
            {'o', g_gyro_trace_record.state, g_gyro_trace_record.start_ms, g_gyro_trace_record.count},
            {'c', g_gyro_trace_record.axis, g_gyro_trace_record.hz | (uint32_t)g_gyro_trace_record.bandwidth_hz << 16, trial_id},
            {'j', gyro_trace_fs_sel(&g_gyro_trace_record), g_gyro_trace_record.span_us, trial_id}
        };
        if (metadata_sent < 3u) {
            remote_frame_encode(buffer, metadata[metadata_sent]);
            if (serial_write_preview((const char *)buffer, REMOTE_FRAME_SIZE)) ++metadata_sent;
        } else if (gyro_sent < g_gyro_trace_record.count) send_gyro_rows(buffer);
        else {
            remote_frame_encode(buffer, (struct remote_message){'z',16u,trial_id,g_gyro_trace_record.count});
            if (serial_write_preview((const char *)buffer, REMOTE_FRAME_SIZE)) phase = IDLE;
        }
        return;
    }
    const bool powered = record.collective != 0u;
    if (now - issued > (uint32_t)(powered ? MAX_POWER_EXPORT_MS + record.duration_ms : MAX_SESSION_MS)) {
        phase = IDLE;
        return;
    }
    unsigned length = REMOTE_FRAME_SIZE;
    const bool has_gyro = powered && (record.return_profile & PID_PROFILE_GYRO_TRACE);
    const bool has_stop = powered && (record.return_profile & PID_PROFILE_GUARD_INFO);
    const unsigned metadata_base = powered ? (record.closed_loop_axes ? 8u : 7u) : 3u;
    if (metadata_sent < metadata_base + (has_gyro ? 3u : 0u) + (has_stop ? 4u : 0u)) {
        const uint32_t gains = record.milli_gain[0] | (uint32_t)record.milli_gain[1] << 16;
        const struct remote_message metadata[] = {
            {'m', record.axis, record.started_ms, (uint16_t)record.target},
            {'n', 0, gains, record.milli_gain[2]},
            {'f', persisted, persisted == FLASH_OK ? record.sequence : 0u, trial_id},
            {'t', record.stop_reason, record.collective | (uint32_t)record.duration_ms << 16, record.vin_mv},
            {'v', 0, record.all_gains[0] | (uint32_t)record.all_gains[1] << 16, record.all_gains[2]},
            {'v', 1, record.all_gains[3] | (uint32_t)record.all_gains[4] << 16, record.all_gains[5]},
            {'v', 2, record.all_gains[6] | (uint32_t)record.all_gains[7] << 16, record.all_gains[8]},
            {'b', record.closed_loop_axes, record.return_profile, trial_id}
        };
        const struct remote_message gyro_metadata[] = {
            {'o', g_gyro_trace_record.state, g_gyro_trace_record.start_ms, g_gyro_trace_record.count},
            {'c', g_gyro_trace_record.axis, g_gyro_trace_record.hz | (uint32_t)g_gyro_trace_record.bandwidth_hz << 16, trial_id},
            {'j', gyro_trace_fs_sel(&g_gyro_trace_record), g_gyro_trace_record.span_us, trial_id}
        };
        const struct remote_message stop_metadata[] = {
            {'q',0,record.stop_power_age_ms,trial_id},
            {'k',0,record.stop_dshot_errors,trial_id},
            {'l',0,record.stop_vin_mv | (uint32_t)record.stop_power_flags<<16,trial_id},
            {'a',0,record.stop_rotation_cos_q15,trial_id}
        };
        const unsigned extra = metadata_sent - metadata_base;
        const struct remote_message value = metadata_sent < metadata_base ? metadata[metadata_sent] :
            has_gyro && extra<3u ? gyro_metadata[extra] : stop_metadata[extra-(has_gyro?3u:0u)];
        remote_frame_encode(buffer,value);
        if (serial_write_preview((const char *)buffer, length)) ++metadata_sent;
        return;
    }
    /* Rows come from the window the Flash task reads ahead; used may only shrink
     * there (an unreadable row ends the export). */
    struct pid_record_row row = {0};
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const unsigned total = used;
    const bool have = sent < loaded;
    if (have) row = ring[sent % RING_ROWS];
    OS_EXIT_CRITICAL();
    if (sent < total) {
        if (!have) return;
        if (powered) {
            remote_pid_encode(buffer, (uint16_t)sent, trial_id, (const uint8_t *)&row);
            if (serial_write_preview((const char *)buffer, sizeof buffer)) ++sent;
            return;
        }
        const uint32_t measured = (uint16_t)row.rate | (uint32_t)(uint16_t)row.output << 16;
        const uint32_t terms = (uint16_t)row.p | (uint32_t)(uint16_t)row.i << 16;
        const uint32_t cross_rates = (uint16_t)row.other_rate[0] | (uint32_t)(uint16_t)row.other_rate[1] << 16;
        remote_frame_encode(buffer, (struct remote_message){'=', (uint8_t)sent, measured, row.ms});
        remote_frame_encode(buffer + REMOTE_FRAME_SIZE,
                            (struct remote_message){'+', row.limited, terms, (uint16_t)row.d});
        remote_frame_encode(buffer + 2u * REMOTE_FRAME_SIZE,
                            (struct remote_message){'x', (uint8_t)sent, cross_rates, trial_id});
        length *= 3u;
    } else if (has_gyro && gyro_sent < g_gyro_trace_record.count) {
        send_gyro_rows(buffer);
        return;
    } else {
        const uint8_t flags = 2u | complete | (powered ? 4u : 0u) |
                              (powered && record.closed_loop_axes ? 8u : 0u) | (has_gyro ? 16u : 0u);
        remote_frame_encode(buffer, (struct remote_message){'z', flags, trial_id, (uint16_t)total});
    }
    if (serial_write_preview((const char *)buffer, length)) {
        if (sent < total) ++sent;
        else phase = IDLE;
    }
}
