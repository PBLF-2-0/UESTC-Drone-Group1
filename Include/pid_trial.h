#ifndef PID_TRIAL_H
#define PID_TRIAL_H

#include <stdbool.h>
#include <stdint.h>
#include "w25q128.h"
#include "remote_bench.h"

enum { PID_TRIAL_MS = 3000u, PID_TRIAL_RATE_LIMIT_DECI_DPS = 300 };
enum { PID_POWER_IMU_MAX_AGE_MS = 28, PID_POWER_RAMP_MS = 800, PID_POWER_STEP_MS = 500, PID_POWER_RETURN_MS = 1300 };
/* U.value: axis in bits 0..1 and independent fixture / stimulus options. */
enum { PID_POWER_SINGLE_AXIS = 4u, PID_POWER_BRAKE_THEN_CENTER = 8u,
       PID_POWER_CLEAR = 254u, PID_POWER_QUERY = 255u };
enum { PID_POWER_ZERO_RATE_MS = 500u, PID_POWER_BLEND_MS = 500u };
/* Bench angle loop: same level gain (1/s) and rate limit (rad/s) as the hop stage
 * defaults in stage_control.c (TUNE hop level 3000 -> 3.0, bounded to 0.65 rad/s).
 * A powered run with target 0 is an attitude hold: no step, the angle loop runs throughout. */
#define PID_BENCH_LEVEL_GAIN 3.0f
#define PID_BENCH_RATE_LIMIT .65f
enum { PID_POWER_GYRO_TRACE = 16u, PID_POWER_GYRO_WIDE = 32u, PID_PROFILE_GYRO_WIDE = 0x2000u,
       PID_PROFILE_GUARD_INFO = 0x4000u, PID_PROFILE_GYRO_TRACE = 0x8000u,
       PID_HOLD_MIN_MS = 800u, PID_HOLD_MAX_MS = 3000u };
/* Keep 0/1 compatible with historical direct/braked 800 ms runs. */
static inline unsigned pid_profile_hold_ms(unsigned profile)
{ unsigned n = (profile >> 1) & 1023u; return n ? n * 10u : 800u; }
static inline bool pid_profile_valid(unsigned profile)
{
    const unsigned hold = pid_profile_hold_ms(profile);
    return !(profile & ~0xe7ffu) && hold >= PID_HOLD_MIN_MS && hold <= PID_HOLD_MAX_MS &&
           (!(profile & PID_PROFILE_GYRO_WIDE) || (profile & PID_PROFILE_GYRO_TRACE));
}
struct pid_imu {
    float q[4];
    float radians[3];
    uint32_t tick;     /* OS tick (ms) of the sample at the data-ready edge */
    bool valid;
    /* DWT cycle count at the data-ready edge (BOARD_CPU_HZ per second), or at
     * the start of a catch-up read without an edge: dt between two samples in
     * microseconds is (cycles - previous) / (BOARD_CPU_HZ / 1000000). */
    uint32_t cycles;
};
struct rate_pid_gains { float kp, ki, kd; };
struct rate_pid {
    struct rate_pid_gains gains;
    float integral, previous_rate, derivative;
    bool has_previous;
};
struct rate_pid_result {
    float p, i, d, output;
    bool limited;
};

/* Input in rad/s, time in seconds, output as a fraction of available authority. */
bool rate_pid_update(struct rate_pid *state, float target, float rate, float dt,
                     struct rate_pid_result *result);

/* Signed thrust corrections in the established M1..M4 order. No collective term. */
void rate_pid_mix(const int16_t correction[3], int16_t motors[4]);
/* D-term low-pass (Hz), output and integral limits shared by the bench and the
 * flight stages; defaults 15 Hz, 0.25, 0.15 (flight parameters 5..7). */
void rate_pid_configure(float filter_hz, float output_limit, float integral_limit);
extern volatile int16_t g_pid_mix_preview[4];

/* The trial records controller results from the live gyro without commanding ESCs. */
bool pid_trial_busy(void);
enum pid_gain_change { PID_GAINS_REJECTED, PID_GAINS_UNCHANGED, PID_GAINS_CHANGED };
enum pid_gain_change pid_trial_set_gains(unsigned axis, uint16_t kp, uint16_t ki, uint16_t kd);
uint16_t pid_trial_get_gain(unsigned index);
uint16_t pid_trial_start(uint8_t axis, int16_t target_deci_dps, uint32_t now);
uint16_t pid_trial_recall(uint8_t recent, uint32_t now);
uint16_t pid_trial_gyro_start(uint8_t axis, uint32_t now);
void pid_trial_read_gyro(const int16_t gyro[3], const float gyro_bias[3],
                         bool bias_ready, uint32_t now);
bool pid_trial_power_config(uint8_t axis_options, int16_t target, uint16_t collective, uint16_t duration_ms);
struct remote_message pid_trial_power_setting(struct remote_message request);
struct remote_message pid_trial_hold_setting(struct remote_message request);
uint16_t pid_trial_power_start(const struct pid_imu *imu, uint16_t vin, uint32_t now);
uint8_t pid_trial_start_failure(void);
struct remote_message pid_trial_start_request(struct remote_bench *bench,struct remote_message request,
    const struct pid_imu *imu,uint16_t vin,uint32_t now,enum remote_stop_reason guard,bool ch8_allowed);
bool pid_trial_power_active(void);
void pid_trial_power_clear_config(void);
enum remote_stop_reason pid_trial_power_tick(const struct pid_imu *imu, uint32_t now,
                                             uint16_t commands[4]);
void pid_trial_power_applied(const volatile uint16_t commands[4]);
void pid_trial_power_stop(enum remote_stop_reason reason);
void pid_trial_stop_observation(uint32_t power_age,uint32_t flags,uint32_t vin,uint32_t dshot_errors);
void pid_trial_send(uint32_t now);
/* Board Flash task: streams a capture into the archive, seals it, opens a
 * recall and reads export rows ahead. True while it should be polled fast. */
bool pid_trial_flash_service(enum flash_result archive_status);
/* Rows lost because the capture ring was full (the Flash task stalled). */
uint32_t pid_trial_dropped_rows(void);

#endif
