#include "motor_bench.h"

void motor_bench_init(struct motor_bench *bench, uint32_t now_ms)
{
    *bench = (struct motor_bench){BENCH_ARMING, now_ms, MOTOR_MIN_US, 0u};
}

static void step(struct motor_bench *bench, uint32_t now_ms,
                 bool pressed, bool raw_pressed, bool cycle_on_tap)
{
    uint32_t elapsed = now_ms - bench->since_ms;
    bench->pulse_us = MOTOR_MIN_US;

    switch (bench->phase) {
    case BENCH_ARMING:
        if (elapsed >= MOTOR_ARM_MS) bench->phase = BENCH_WAIT_RELEASE;
        break;
    case BENCH_WAIT_RELEASE:
        if (!pressed && !raw_pressed) {
            bench->phase = BENCH_READY;
            bench->since_ms = now_ms;
        }
        break;
    case BENCH_READY:
        if (pressed && raw_pressed) {
            bench->phase = BENCH_HOLDING;
            bench->since_ms = now_ms;
        }
        break;
    case BENCH_HOLDING:
        if (!pressed) {
            if (cycle_on_tap && elapsed < MOTOR_BENCH_HOLD_MS)
                bench->selected = (bench->selected + 1u) % MOTOR_BENCH_CHANNELS;
            bench->phase = BENCH_READY;
            bench->since_ms = now_ms;
        } else if (raw_pressed && elapsed >= MOTOR_BENCH_HOLD_MS) {
            bench->phase = BENCH_RUNNING;
            bench->since_ms = now_ms;
            bench->pulse_us = MOTOR_TEST_US;
        }
        break;
    case BENCH_RUNNING:
        if (!pressed || !raw_pressed || elapsed >= MOTOR_MAX_RUN_MS)
            bench->phase = BENCH_WAIT_RELEASE;
        else
            bench->pulse_us = MOTOR_TEST_US;
        break;
    default:
        bench->phase = BENCH_WAIT_RELEASE;
        break;
    }
}

void motor_bench_step(struct motor_bench *bench, uint32_t now_ms, bool pressed, bool raw_pressed)
{
    step(bench, now_ms, pressed, raw_pressed, true);
}

void motor_bench_group_init(struct motor_bench_group *group, uint32_t now_ms)
{
    group->focus = 0u;
    for (unsigned i = 0; i < MOTOR_BENCH_CHANNELS; ++i) {
        motor_bench_init(&group->motors[i], now_ms);
        group->motors[i].selected = (uint8_t)i;
    }
}

uint8_t motor_bench_group_step(struct motor_bench_group *group, uint32_t now_ms,
                              uint8_t stable, uint8_t raw, struct motor_bench *display)
{
    uint8_t active = 0u;
    for (unsigned i = 0; i < MOTOR_BENCH_CHANNELS; ++i) {
        struct motor_bench *motor = &group->motors[i];
        const unsigned mask = 1u << i;
        const enum motor_bench_phase before = motor->phase;
        step(motor, now_ms, (stable & mask) != 0u, (raw & mask) != 0u, false);
        if (before == BENCH_READY && motor->phase == BENCH_HOLDING) group->focus = (uint8_t)i;
        if (motor->pulse_us == MOTOR_TEST_US) active |= (uint8_t)mask;
    }
    unsigned displayed = group->focus;
    if (active && !(active & (1u << displayed))) {
        for (displayed = 0; !(active & (1u << displayed)); ++displayed) { }
    }
    *display = group->motors[displayed];
    return active;
}

bool motor_bench_led(const struct motor_bench *bench, uint32_t now_ms)
{
    if (bench->phase == BENCH_RUNNING) return true;
    if (bench->phase != BENCH_READY) return false;
    uint32_t slot = ((now_ms - bench->since_ms) % 2000u) / 150u;
    return slot < (uint32_t)(bench->selected + 1u) * 2u && slot % 2u == 0u;
}
