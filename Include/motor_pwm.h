#ifndef MOTOR_PWM_H
#define MOTOR_PWM_H
#include <stdint.h>
/* PCB ESC_PWM1..4, TIM3_CH1..4, AF2. */
#define MOTOR_M1_PORT 'A'
#define MOTOR_M1_PIN 6u
#define MOTOR_M2_PORT 'A'
#define MOTOR_M2_PIN 7u
#define MOTOR_M3_PORT 'B'
#define MOTOR_M3_PIN 0u
#define MOTOR_M4_PORT 'B'
#define MOTOR_M4_PIN 1u
void motor_pwm_init(void);
void motor_pwm_write(uint16_t pulse_us); /* Legacy M1 entry point. */
/* channel is zero-based M1..M4. An invalid channel sets all four to minimum. */
void motor_pwm_write_channel(uint8_t channel, uint16_t pulse_us);
void motor_pwm_stop(void);
#endif
