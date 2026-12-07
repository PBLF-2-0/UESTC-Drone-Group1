#ifndef MOTOR_BENCH_H
#define MOTOR_BENCH_H

#include <stdbool.h>
#include <stdint.h>
#include "motor_control.h"

enum { MOTOR_BENCH_CHANNELS = 4, MOTOR_BENCH_HOLD_MS = 800 };
enum motor_bench_phase {
    BENCH_ARMING, BENCH_WAIT_RELEASE, BENCH_READY, BENCH_HOLDING, BENCH_RUNNING,
    BENCH_REMOTE_SAFE, BENCH_REMOTE_ARMED, BENCH_REMOTE_LOST
};
struct motor_bench {
    enum motor_bench_phase phase;
    uint32_t since_ms;
    uint16_t pulse_us;
    uint8_t selected; /* 0..3 maps to PCB M1..M4. */
};
struct motor_bench_group {
    struct motor_bench motors[MOTOR_BENCH_CHANNELS];
    uint8_t focus;
};

void motor_bench_init(struct motor_bench *bench, uint32_t now_ms);
void motor_bench_step(struct motor_bench *bench, uint32_t now_ms,
                      bool pressed, bool raw_pressed);
bool motor_bench_led(const struct motor_bench *bench, uint32_t now_ms);
void motor_bench_group_init(struct motor_bench_group *group, uint32_t now_ms);
uint8_t motor_bench_group_step(struct motor_bench_group *group, uint32_t now_ms,
                              uint8_t stable, uint8_t raw, struct motor_bench *display);

#endif
