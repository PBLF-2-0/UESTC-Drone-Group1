#ifndef REMOTE_BENCH_H
#define REMOTE_BENCH_H

#include <stdbool.h>
#include <stdint.h>

enum {
    REMOTE_FRAME_SIZE = 12,
    REMOTE_IMU_FRAME_SIZE = 19,
    REMOTE_ATTITUDE_FRAME_SIZE = 15,
    REMOTE_PID_ROW_SIZE = 28, REMOTE_PID_FRAME_SIZE = REMOTE_PID_ROW_SIZE + 8,
    /* Second byte of a 36-byte row frame: PID archive rows, flight recorder rows. */
    REMOTE_PID_ROW_TYPE = 0x57, REMOTE_FLIGHT_ROW_TYPE = 0x56,
    REMOTE_PREVIEW_RAW = 1, REMOTE_PREVIEW_OFF = 2, REMOTE_PREVIEW_ATTITUDE = 3,
    REMOTE_LEASE_MS = 100,
    REMOTE_HELLO_MS = 750,
    REMOTE_INTERBYTE_MS = 35,
    REMOTE_STAMP_SKEW_MS = 80
};

enum remote_stop_reason {
    REMOTE_SAFE, REMOTE_EXPLICIT_STOP, REMOTE_LINK_LOST,
    REMOTE_POWER_LOST, REMOTE_RUN_LIMIT, REMOTE_IO_FAULT,
    REMOTE_RC_STOP,
    REMOTE_IMU_LOST, REMOTE_POSE_LIMIT,
    REMOTE_POWER_STALE, REMOTE_POWER_INVALID, REMOTE_UNDERVOLTAGE,
    REMOTE_MODE_CHANGED, REMOTE_NOT_READY
};
enum remote_start_failure { REMOTE_START_TOKEN = 64u, REMOTE_START_HEARTBEAT,
    REMOTE_START_CONFIG, REMOTE_START_MOVING, REMOTE_START_TILT };

struct remote_message {
    uint8_t kind, value;
    uint32_t token;
    uint16_t stamp;
};

struct remote_parser {
    uint8_t bytes[REMOTE_FRAME_SIZE];
    uint8_t length;
    uint32_t last_byte_ms;
};

struct remote_bench {
    uint32_t token, token_source, issued_ms, run_started_ms, last_frame_ms;
    uint16_t last_stamp;
    uint8_t mask;
    bool armed, has_run, challenge_can_arm, received_heartbeat;
    enum remote_stop_reason reason;
};

void remote_frame_encode(uint8_t bytes[REMOTE_FRAME_SIZE], struct remote_message message);
/* Raw accelerometer and gyro counts. flags: REMOTE_IMU_VALID, REMOTE_IMU_GYRO_FS2000 (the gyro
 * counts are at +-2000 deg/s, 16.4 LSB per deg/s; without it +-500 deg/s, 65.5). */
enum { REMOTE_IMU_VALID = 1u, REMOTE_IMU_GYRO_FS2000 = 2u };
void remote_imu_encode(uint8_t bytes[REMOTE_IMU_FRAME_SIZE], uint16_t tick, uint8_t flags,
                       const int16_t axes[6]);
void remote_attitude_encode(uint8_t bytes[REMOTE_ATTITUDE_FRAME_SIZE], uint16_t tick,
                            bool valid, bool bias_ready, const int16_t q[4]);
void remote_row_encode(uint8_t bytes[REMOTE_PID_FRAME_SIZE], uint8_t type, uint16_t index, uint16_t id,
                       const uint8_t row[REMOTE_PID_ROW_SIZE]);
void remote_pid_encode(uint8_t bytes[REMOTE_PID_FRAME_SIZE], uint16_t index, uint16_t id,
                       const uint8_t row[REMOTE_PID_ROW_SIZE]);
bool remote_frame_feed(struct remote_parser *parser, uint8_t byte, uint32_t now,
                       struct remote_message *message);
void remote_bench_stop(struct remote_bench *bench, enum remote_stop_reason reason);
/* CH8 (SWD) power switch for the PID bench: allowed at 1850..2150 us, or at
 * 850..1150 us when SWD is reversed (stage setup reverse bit 4, the same
 * switch that powers the flight stages). */
bool remote_bench_check_ch8(struct remote_bench *bench, bool enabled, bool fresh, uint16_t channel_us, bool reversed);
uint8_t remote_bench_poll(struct remote_bench *bench, uint32_t now, bool arm_allowed);
struct remote_message remote_bench_request(struct remote_bench *bench,
                                           struct remote_message request, uint32_t now,
                                           bool arm_allowed);
#endif
