#ifndef MOTOR_INPUTS_H
#define MOTOR_INPUTS_H

#include "board.h"
#include "control.h"
#include "motor_bench.h"

#if defined(ENABLE_DIRECT_MOTOR_KEYS) && ENABLE_DIRECT_MOTOR_KEYS
enum { MOTOR_KEY_COUNT = MOTOR_BENCH_CHANNELS };
struct motor_input_bench { struct motor_bench_group group; };
static inline uint8_t motor_read_keys(void) { return board_motor_keys(); }
static inline void motor_inputs_init(struct motor_input_bench *bench, uint32_t now)
{
    motor_bench_group_init(&bench->group, now);
}
static inline uint8_t motor_inputs_step(struct motor_input_bench *bench, uint32_t now,
                                        uint8_t stable, uint8_t raw, struct motor_bench *display)
{
    return motor_bench_group_step(&bench->group, now, stable, raw, display);
}
#else
enum { MOTOR_KEY_COUNT = 1 };
struct motor_input_bench { struct motor_bench single; };
static inline uint8_t motor_read_keys(void) { return board_button_pressed() ? 1u : 0u; }
static inline void motor_inputs_init(struct motor_input_bench *bench, uint32_t now)
{
    motor_bench_init(&bench->single, now);
}
static inline uint8_t motor_inputs_step(struct motor_input_bench *bench, uint32_t now,
                                        uint8_t stable, uint8_t raw, struct motor_bench *display)
{
    motor_bench_step(&bench->single, now, stable != 0u, raw != 0u);
    *display = bench->single;
    return (uint8_t)(display->pulse_us == MOTOR_TEST_US ? 1u << display->selected : 0u);
}
#endif

static inline uint8_t motor_filter_keys(struct button_filter filters[MOTOR_KEY_COUNT], uint8_t raw)
{
    uint8_t stable = 0u;
    for (unsigned i = 0; i < MOTOR_KEY_COUNT; ++i) {
        const uint8_t mask = (uint8_t)(1u << i);
        (void)button_sample(&filters[i], (raw & mask) != 0u);
        if (filters[i].stable) stable |= mask;
    }
    return stable;
}

#endif
