#ifndef MOTOR_OUTPUT_H
#define MOTOR_OUTPUT_H

#include <stdbool.h>
#include <stdint.h>
#include "motor_bench.h"
#include "motor_dshot.h"

#if defined(ENABLE_DSHOT) && ENABLE_DSHOT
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
static inline bool motor_output_write_commands(const uint16_t commands[MOTOR_BENCH_CHANNELS], uint32_t now_ms)
{
    return motor_dshot_write_commands(commands, now_ms);
}
static inline uint8_t motor_output_active_mask(void) { return (uint8_t)g_dshot.active_mask; }
static inline uint32_t motor_output_errors(void) { return g_dshot.errors; }
static inline bool motor_output_fault(void) { return g_dshot.fault; }
static inline uint16_t motor_output_throttle(void) { return (uint16_t)g_dshot.throttle; }
static inline const volatile uint16_t *motor_output_applied(void) { return g_dshot.command; }
#else
#include "motor_pwm.h"
/* Control/link task period stays 2 ms; TIM3 hardware preload updates the 50 Hz PWM cleanly. */
enum { MOTOR_OUTPUT_PERIOD_MS = DSHOT_UPDATE_MS };
#define MOTOR_TELEMETRY_FIELD "motor_us"
static inline uint32_t motor_output_command(const volatile struct motor_bench *motor)
{
    (void)motor;
    uint16_t highest = MOTOR_MIN_US;
    for (unsigned i = 0; i < MOTOR_BENCH_CHANNELS; ++i)
        if (g_motor_pwm.pulse_us[i] > highest) highest = g_motor_pwm.pulse_us[i];
    return highest;
}
static inline void motor_output_init(void) { motor_pwm_init(); }
static inline void motor_output_stop(void) { motor_pwm_stop(); }
static inline bool motor_output_write(const struct motor_bench *motor, uint8_t active_mask, uint32_t now_ms)
{
    (void)motor;
    uint16_t commands[MOTOR_BENCH_CHANNELS];
    for (unsigned i = 0; i < MOTOR_BENCH_CHANNELS; ++i)
        commands[i] = (active_mask & (1u << i)) ? DSHOT_BENCH_THROTTLE : 0u;
    return motor_pwm_write_commands(commands, now_ms);
}
static inline bool motor_output_write_commands(const uint16_t commands[MOTOR_BENCH_CHANNELS], uint32_t now_ms)
{
    return motor_pwm_write_commands(commands, now_ms);
}
static inline uint8_t motor_output_active_mask(void) { return (uint8_t)g_motor_pwm.active_mask; }
static inline uint32_t motor_output_errors(void) { return g_motor_pwm.errors; }
static inline bool motor_output_fault(void) { return g_motor_pwm.fault; }
static inline uint16_t motor_output_throttle(void) { return (uint16_t)g_motor_pwm.throttle; }
static inline const volatile uint16_t *motor_output_applied(void) { return g_motor_pwm.command; }
#endif

#endif
