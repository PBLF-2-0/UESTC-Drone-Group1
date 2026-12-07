#ifndef MOTOR_OUTPUT_H
#define MOTOR_OUTPUT_H

#include "motor_bench.h"

#if defined(ENABLE_DSHOT) && ENABLE_DSHOT
#include "motor_dshot.h"
enum { MOTOR_OUTPUT_PERIOD_MS = DSHOT_UPDATE_MS };
#define MOTOR_TELEMETRY_FIELD "motor_dshot"
static inline uint32_t motor_output_command(const volatile struct motor_bench *motor)
{
    (void)motor;
    return g_dshot.throttle;
}
static inline void motor_output_init(void) { motor_dshot_init(); }
static inline void motor_output_stop(void) { motor_dshot_stop(); }
static inline bool motor_output_write(const struct motor_bench *motor, uint8_t active_mask, uint32_t now_ms)
{
    (void)motor;
    return motor_dshot_write(active_mask, now_ms);
}
#else
#include "motor_pwm.h"
enum { MOTOR_OUTPUT_PERIOD_MS = 10 };
#define MOTOR_TELEMETRY_FIELD "motor_us"
static inline uint32_t motor_output_command(const volatile struct motor_bench *motor)
{
    return motor->pulse_us;
}
static inline void motor_output_init(void) { motor_pwm_init(); }
static inline void motor_output_stop(void) { motor_pwm_stop(); }
static inline bool motor_output_write(const struct motor_bench *motor, uint8_t active_mask, uint32_t now_ms)
{
    (void)active_mask;
    (void)now_ms;
    motor_pwm_write_channel(motor->selected, motor->pulse_us);
    return true;
}
#endif

#endif
