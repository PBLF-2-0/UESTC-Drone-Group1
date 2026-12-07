#ifndef MOTOR_DSHOT_H
#define MOTOR_DSHOT_H

#include <stdbool.h>
#include <stdint.h>
#include "motor_bench.h"

enum {
    DSHOT_RATE = 300000, DSHOT_FRAME_BITS = 16, DSHOT_IDLE_BITS = 4,
    DSHOT_FRAME_SLOTS = DSHOT_FRAME_BITS + DSHOT_IDLE_BITS,
    DSHOT_MIN_THROTTLE = 48, DSHOT_MAX_THROTTLE = 2047,
    DSHOT_BENCH_THROTTLE = 248, DSHOT_UPDATE_MS = 2,
    /* A DMA error (or a frame not finished in time) is counted and the next
     * frame is sent as usual; only this many failed frames in a row (6 ms
     * without a good frame at the 2 ms update) latch the output off. */
    DSHOT_FAULT_LIMIT = 3
};

struct dshot_observation {
    uint32_t submitted, completed, errors, throttle, active_mask, encodes;
    uint16_t command[MOTOR_BENCH_CHANNELS];
    uint32_t retried;  /* errors followed by a new frame (not latched) */
    bool fault;        /* latched after DSHOT_FAULT_LIMIT failed frames in a row */
};

extern volatile struct dshot_observation g_dshot;

void motor_dshot_encode(uint16_t slots[DSHOT_FRAME_SLOTS][MOTOR_BENCH_CHANNELS],
                        uint8_t active_mask);
void motor_dshot_encode_commands(uint16_t slots[DSHOT_FRAME_SLOTS][MOTOR_BENCH_CHANNELS],
                                 const uint16_t commands[MOTOR_BENCH_CHANNELS]);
void motor_dshot_init(void);
bool motor_dshot_write(uint8_t active_mask, uint32_t now_ms);
bool motor_dshot_write_commands(const uint16_t commands[MOTOR_BENCH_CHANNELS], uint32_t now_ms);
void motor_dshot_stop(void);

#endif
