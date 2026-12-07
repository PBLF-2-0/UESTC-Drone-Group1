#ifndef MOTOR_PWM_H
#define MOTOR_PWM_H

#include <stdbool.h>
#include <stdint.h>
#include "motor_bench.h"

/* ESC PWM outputs on TIM3_CH1..4 (AF2): M1=PA6, M2=PA7, M3=PB0, M4=PB1. */
#define MOTOR_M1_PORT 'A'
#define MOTOR_M1_PIN 6u
#define MOTOR_M2_PORT 'A'
#define MOTOR_M2_PIN 7u
#define MOTOR_M3_PORT 'B'
#define MOTOR_M3_PIN 0u
#define MOTOR_M4_PORT 'B'
#define MOTOR_M4_PIN 1u

enum { MOTOR_PWM_PERIOD_US = 20000u, MOTOR_MAX_US = 2000u }; /* Standard 50 Hz ESC PWM frame (1000..2000 us). */

struct motor_pwm_observation {
    uint32_t submitted, errors, throttle, active_mask;
    uint16_t command[MOTOR_BENCH_CHANNELS];
    uint16_t pulse_us[MOTOR_BENCH_CHANNELS];
    bool fault;
};

extern volatile struct motor_pwm_observation g_motor_pwm;

void motor_pwm_init(void);
void motor_pwm_write(uint16_t pulse_us);
/* channel is zero-based M1..M4. An invalid channel sets all four to minimum. */
void motor_pwm_write_channel(uint8_t channel, uint16_t pulse_us);
/* Maps unified 11-bit commands (0 or 48..2047) to 1000..2000 us PWM pulses. */
bool motor_pwm_write_commands(const uint16_t commands[MOTOR_BENCH_CHANNELS], uint32_t now_ms);
void motor_pwm_stop(void);

#endif
