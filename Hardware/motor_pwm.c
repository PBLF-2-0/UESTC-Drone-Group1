#include "board_clock.h"
#include "motor_bench.h"
#include "motor_dshot.h"
#include "motor_pwm.h"
#include "reg.h"

#define RCC_AHB1ENR MMIO32(0x40023830u)
#define RCC_APB1ENR MMIO32(0x40023840u)
#define GPIOA_BASE 0x40020000u
#define GPIOB_BASE 0x40020400u
#define TIM3_CR1 MMIO32(0x40000400u)
#define TIM3_EGR MMIO32(0x40000414u)
#define TIM3_CCMR1 MMIO32(0x40000418u)
#define TIM3_CCMR2 MMIO32(0x4000041cu)
#define TIM3_CCER MMIO32(0x40000420u)
#define TIM3_PSC MMIO32(0x40000428u)
#define TIM3_ARR MMIO32(0x4000042cu)
#define TIM3_CCR(channel) MMIO32(0x40000434u + 4u * (channel))

enum { PWM1_PRELOAD = (6u << 4) | (1u << 3) };
STATIC_ASSERT(BOARD_TIMCLK1_HZ % 1000000u == 0u, integer_timer_prescaler);
STATIC_ASSERT(MOTOR_TEST_US <= 1200u && MOTOR_TEST_US > MOTOR_MIN_US, bench_throttle_range);

volatile struct motor_pwm_observation g_motor_pwm;

static void pwm_gpio(uint32_t base, unsigned pin)
{
    const unsigned mode_shift = pin * 2u;
    const unsigned af_shift = pin * 4u; /* All four pins use AFRL. */
    MMIO32(base + 0x04u) &= ~(1u << pin); /* Push-pull. */
    MMIO32(base + 0x08u) &= ~(3u << mode_shift);
    MMIO32(base + 0x0cu) = (MMIO32(base + 0x0cu) & ~(3u << mode_shift)) |
                           (2u << mode_shift);
    MMIO32(base + 0x20u) = (MMIO32(base + 0x20u) & ~(15u << af_shift)) |
                           (2u << af_shift);
    MMIO32(base) = (MMIO32(base) & ~(3u << mode_shift)) | (2u << mode_shift);
}

static uint16_t command_to_pulse_us(uint16_t command)
{
    if (!command) return MOTOR_MIN_US;
    const uint32_t span_cmd = DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE;
    const uint32_t span_us = MOTOR_MAX_US - MOTOR_MIN_US;
    const uint32_t offset = (uint32_t)(command - DSHOT_MIN_THROTTLE);
    const uint32_t pulse = MOTOR_MIN_US + (offset * span_us + span_cmd / 2u) / span_cmd;
    return (uint16_t)(pulse > MOTOR_MAX_US ? MOTOR_MAX_US : pulse);
}

void motor_pwm_init(void)
{
    RCC_AHB1ENR |= 3u;
    RCC_APB1ENR |= 1u << 1;
    (void)RCC_APB1ENR;
    TIM3_CR1 = 0u;
    TIM3_CCER = 0u;
    TIM3_PSC = BOARD_TIM_PSC_1MHZ(BOARD_TIMCLK1_HZ);
    TIM3_ARR = MOTOR_PWM_PERIOD_US - 1u;
    TIM3_CCMR1 = PWM1_PRELOAD | (PWM1_PRELOAD << 8);
    TIM3_CCMR2 = TIM3_CCMR1;
    g_motor_pwm = (struct motor_pwm_observation){0};
    motor_pwm_stop(); /* Load safe minimum pulses before enabling outputs. */
    pwm_gpio(GPIOA_BASE, MOTOR_M1_PIN);
    pwm_gpio(GPIOA_BASE, MOTOR_M2_PIN);
    pwm_gpio(GPIOB_BASE, MOTOR_M3_PIN);
    pwm_gpio(GPIOB_BASE, MOTOR_M4_PIN);
    TIM3_CCER = 0x1111u; /* Enable CH1..4 active high. */
    TIM3_CR1 = (1u << 7) | 1u;
}

void motor_pwm_write_channel(uint8_t channel, uint16_t pulse_us)
{
    if (pulse_us < MOTOR_MIN_US) pulse_us = MOTOR_MIN_US;
    if (pulse_us > MOTOR_TEST_US) pulse_us = MOTOR_TEST_US;
    for (unsigned i = 0; i < MOTOR_BENCH_CHANNELS; ++i) {
        const uint16_t us = i == channel ? pulse_us : MOTOR_MIN_US;
        TIM3_CCR(i) = us;
        g_motor_pwm.pulse_us[i] = us;
        g_motor_pwm.command[i] = us > MOTOR_MIN_US ? DSHOT_BENCH_THROTTLE : 0u;
    }
    g_motor_pwm.active_mask = channel < MOTOR_BENCH_CHANNELS && pulse_us > MOTOR_MIN_US ? (1u << channel) : 0u;
    g_motor_pwm.throttle = g_motor_pwm.active_mask ? pulse_us : MOTOR_MIN_US;
    ++g_motor_pwm.submitted;
}

void motor_pwm_write(uint16_t pulse_us)
{
    motor_pwm_write_channel(0u, pulse_us);
}

bool motor_pwm_write_commands(const uint16_t commands[MOTOR_BENCH_CHANNELS], uint32_t now_ms)
{
    (void)now_ms;
    uint16_t pulses[MOTOR_BENCH_CHANNELS];
    uint8_t active_mask = 0u;
    uint16_t highest_cmd = 0u;
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor) {
        const uint16_t cmd = commands[motor];
        if (cmd && (cmd < DSHOT_MIN_THROTTLE || cmd > DSHOT_MAX_THROTTLE)) {
            ++g_motor_pwm.errors;
            g_motor_pwm.fault = true;
            motor_pwm_stop();
            return false;
        }
        pulses[motor] = command_to_pulse_us(cmd);
        if (cmd) {
            active_mask |= (uint8_t)(1u << motor);
            if (cmd > highest_cmd) highest_cmd = cmd;
        }
    }
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor) {
        TIM3_CCR(motor) = pulses[motor];
        g_motor_pwm.command[motor] = commands[motor];
        g_motor_pwm.pulse_us[motor] = pulses[motor];
    }
    g_motor_pwm.active_mask = active_mask;
    g_motor_pwm.throttle = highest_cmd;
    ++g_motor_pwm.submitted;
    return true;
}

void motor_pwm_stop(void)
{
    for (unsigned i = 0; i < MOTOR_BENCH_CHANNELS; ++i) {
        TIM3_CCR(i) = MOTOR_MIN_US;
        g_motor_pwm.command[i] = 0u;
        g_motor_pwm.pulse_us[i] = MOTOR_MIN_US;
    }
    g_motor_pwm.active_mask = 0u;
    g_motor_pwm.throttle = 0u;
    TIM3_EGR = 1u;
}
