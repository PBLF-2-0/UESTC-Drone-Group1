#ifndef MCU_LOAD_H
#define MCU_LOAD_H

#include <stdbool.h>
#include <stdint.h>

struct mcu_load_time {
    uint32_t wall_cycles, idle_cycles;
};

void mcu_load_enable(void);
void mcu_load_set_idle(bool idle);
struct mcu_load_time mcu_load_now(void);
bool mcu_load_busy(struct mcu_load_time before, struct mcu_load_time after,
                   uint16_t *permille);

#endif
