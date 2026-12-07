#include "remote_bench.h"
#include "motor_control.h"

enum { SYNC_FIRST = 0xa5, SYNC_SECOND = 0x5a, MOTOR_MASK = 0x0f };

static uint16_t frame_crc(const uint8_t *payload, unsigned length)
{
    uint16_t crc = 0xffffu;
    for (unsigned i = 0; i < length; ++i) {
        crc ^= (uint16_t)payload[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            const uint16_t poly = (crc & 0x8000u) ? 0x1021u : 0u;
            crc = (uint16_t)((crc << 1) ^ poly);
        }
    }
    return crc;
}

void remote_frame_encode(uint8_t bytes[REMOTE_FRAME_SIZE], struct remote_message message)
{
    bytes[0] = SYNC_FIRST;
    bytes[1] = SYNC_SECOND;
    bytes[2] = message.kind;
    bytes[3] = message.value;
    for (unsigned i = 0; i < 4; ++i)
        bytes[4 + i] = (uint8_t)(message.token >> (8u * i));
    bytes[8] = (uint8_t)message.stamp;
    bytes[9] = (uint8_t)(message.stamp >> 8);
    const uint16_t crc = frame_crc(bytes + 2, 8);
    bytes[10] = (uint8_t)crc;
    bytes[11] = (uint8_t)(crc >> 8);
}

static void encode_preview(uint8_t *bytes, uint8_t type, uint16_t tick, uint8_t flags,
                           const int16_t *values, unsigned count)
{
    bytes[0] = SYNC_FIRST;
    bytes[1] = type;
    bytes[2] = (uint8_t)tick;
    bytes[3] = (uint8_t)(tick >> 8);
    bytes[4] = flags;
    const unsigned end = 5u + 2u * count;
    for (unsigned axis = 0; axis < count; ++axis) {
        const uint16_t sample = (uint16_t)values[axis];
        bytes[5 + 2u * axis] = (uint8_t)sample;
        bytes[6 + 2u * axis] = (uint8_t)(sample >> 8);
    }
    const uint16_t crc = frame_crc(bytes + 2, end - 2u);
    bytes[end] = (uint8_t)crc;
    bytes[end + 1u] = (uint8_t)(crc >> 8);
}

void remote_imu_encode(uint8_t bytes[REMOTE_IMU_FRAME_SIZE], uint16_t tick, uint8_t flags,
                       const int16_t axes[6])
{
    encode_preview(bytes, 0x59, tick, flags, axes, 6u);
}

void remote_attitude_encode(uint8_t bytes[REMOTE_ATTITUDE_FRAME_SIZE], uint16_t tick,
                            bool valid, bool bias_ready, const int16_t q[4])
{
    encode_preview(bytes, 0x58, tick, (valid ? 1u : 0u) | (bias_ready ? 2u : 0u), q, 4u);
}

void remote_pid_encode(uint8_t bytes[REMOTE_PID_FRAME_SIZE], uint16_t index, uint16_t id,
                       const uint8_t row[REMOTE_PID_ROW_SIZE])
{
    remote_row_encode(bytes, REMOTE_PID_ROW_TYPE, index, id, row);
}

void remote_row_encode(uint8_t bytes[REMOTE_PID_FRAME_SIZE], uint8_t type, uint16_t index, uint16_t id,
                       const uint8_t row[REMOTE_PID_ROW_SIZE])
{
    bytes[0] = SYNC_FIRST;
    bytes[1] = type;
    bytes[2] = (uint8_t)index;
    bytes[3] = (uint8_t)(index >> 8);
    bytes[4] = (uint8_t)id;
    bytes[5] = (uint8_t)(id >> 8);
    for (unsigned i = 0; i < REMOTE_PID_ROW_SIZE; ++i) bytes[i + 6u] = row[i];
    const unsigned end = REMOTE_PID_FRAME_SIZE - 2u;
    const uint16_t crc = frame_crc(bytes + 2, end - 2u);
    bytes[end] = (uint8_t)crc;
    bytes[end + 1u] = (uint8_t)(crc >> 8);
}

bool remote_frame_feed(struct remote_parser *parser, uint8_t byte, uint32_t now,
                       struct remote_message *message)
{
    if (now - parser->last_byte_ms >= REMOTE_INTERBYTE_MS) parser->length = 0;
    parser->last_byte_ms = now;
    if (parser->length == 0 && byte != SYNC_FIRST) return false;
    if (parser->length == 1 && byte != SYNC_SECOND) {
        parser->length = byte == SYNC_FIRST ? 1u : 0u;
        return false;
    }
    parser->bytes[parser->length++] = byte;
    if (parser->length < REMOTE_FRAME_SIZE) return false;

    const uint8_t *bytes = parser->bytes;
    const uint16_t crc = (uint16_t)(bytes[10] | (uint16_t)bytes[11] << 8);
    parser->length = 0;
    if (crc != frame_crc(bytes + 2, 8)) return false;
    *message = (struct remote_message){
        .kind = bytes[2], .value = bytes[3], .stamp = (uint16_t)(bytes[8] | (uint16_t)bytes[9] << 8)
    };
    for (unsigned i = 0; i < 4; ++i)
        message->token |= (uint32_t)bytes[4 + i] << (8u * i);
    return true;
}

void remote_bench_stop(struct remote_bench *bench, enum remote_stop_reason reason)
{
    bench->armed = false;
    bench->has_run = false;
    bench->challenge_can_arm = false;
    bench->received_heartbeat = false;
    bench->mask = 0;
    bench->token = 0;
    bench->reason = reason;
}

bool remote_bench_check_ch8(struct remote_bench *bench, bool enabled, bool fresh, uint16_t channel_us, bool reversed)
{
    /* SWD reversed (stage setup reverse bit 4): power is allowed at the low end. */
    const unsigned us = reversed && channel_us <= 3000u ? 3000u - channel_us : channel_us;
    if (!enabled || (fresh && us >= 1850u && us <= 2150u)) return true;
    if (bench->armed || bench->token) remote_bench_stop(bench, REMOTE_RC_STOP);
    return false;
}

uint8_t remote_bench_poll(struct remote_bench *bench, uint32_t now, bool arm_allowed)
{
    if (bench->armed) {
        if (!arm_allowed)
            remote_bench_stop(bench, REMOTE_POWER_LOST);
        else if (bench->received_heartbeat ? now - bench->last_frame_ms >= REMOTE_LEASE_MS :
                                             now - bench->issued_ms >= REMOTE_HELLO_MS)
            remote_bench_stop(bench, REMOTE_LINK_LOST);
        else if (bench->has_run && now - bench->run_started_ms >= MOTOR_MAX_RUN_MS)
            remote_bench_stop(bench, REMOTE_RUN_LIMIT);
    } else if (now - bench->issued_ms >= REMOTE_HELLO_MS) {
        bench->token = 0;
    }
    return bench->mask;
}

static struct remote_message next_token(struct remote_bench *bench, uint32_t now,
                                        uint8_t reply, uint8_t value)
{
    /* A single-use freshness token, not an authentication secret. */
    uint32_t token = bench->token_source;
    if (!token) token = 1u;
    token ^= token << 13;
    token ^= token >> 17;
    token ^= token << 5;
    bench->token_source = bench->token = token;
    bench->issued_ms = now;
    return (struct remote_message){.kind = reply, .value = value, .token = token};
}

struct remote_message remote_bench_request(struct remote_bench *bench,
                                           struct remote_message request, uint32_t now,
                                           bool arm_allowed)
{
    remote_bench_poll(bench, now, arm_allowed);
    if (request.kind == 'S') {
        remote_bench_stop(bench, REMOTE_EXPLICIT_STOP);
        return (struct remote_message){.kind = 's'};
    }
    if (request.kind == 'H' && !bench->armed && !request.value && !request.token) {
        bench->challenge_can_arm = arm_allowed;
        return next_token(bench, now, 'h', arm_allowed ? 1u : 0u);
    }

    if (request.token && request.token == bench->token) {
        if (request.kind == 'A' && !request.value && !bench->armed &&
            bench->challenge_can_arm && arm_allowed) {
            bench->armed = true;
            bench->reason = REMOTE_SAFE;
            return next_token(bench, now, 'a', 0);
        }
        /* The client stamp is the low 16 bits of its run clock: compare modulo
         * 2^16 so a heartbeat keeps working past 65.5 s after arming. */
        const int32_t skew = (int16_t)(uint16_t)((uint16_t)(now - bench->issued_ms) - request.stamp);
        if (request.kind == 'R' && bench->armed && request.value <= MOTOR_MASK &&
            (!bench->received_heartbeat || (int16_t)(uint16_t)(request.stamp - bench->last_stamp) > 0) &&
            skew >= -REMOTE_STAMP_SKEW_MS && skew <= REMOTE_STAMP_SKEW_MS) {
            if (request.value && !bench->has_run) {
                bench->has_run = true;
                bench->run_started_ms = now;
            }
            bench->mask = request.value;
            bench->received_heartbeat = true;
            bench->last_frame_ms = now;
            bench->last_stamp = request.stamp;
            return (struct remote_message){'r', bench->mask, bench->token, request.stamp};
        }
    }
    return (struct remote_message){.kind = 'e', .value = (uint8_t)bench->reason};
}
