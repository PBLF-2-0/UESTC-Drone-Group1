#include "mcu_load.h"
#include "reg.h"
#include "ucos_ii.h"

#define CYCLE_COUNTER MMIO32(0xe0001004u)

static volatile bool enabled, idle;
static volatile uint32_t idle_start, idle_total;

void mcu_load_enable(void)
{
    /* Called after DWT initialization and before the scheduler starts. */
    idle = false;
    idle_total = 0u;
    enabled = true;
}

void mcu_load_set_idle(bool next_idle)
{
    /* Only idle/active transitions touch DWT. Hooks execute with valid
     * kernel priorities masked, so the counter and the epoch stay paired. */
    if (!enabled || idle == next_idle) return;
    const uint32_t now = CYCLE_COUNTER;
    if (idle) idle_total += now - idle_start;
    else idle_start = now;
    idle = next_idle;
}

struct mcu_load_time mcu_load_now(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const uint32_t now = CYCLE_COUNTER;
    const struct mcu_load_time sampled = {
        now, idle_total + (idle ? now - idle_start : 0u)
    };
    OS_EXIT_CRITICAL();
    return sampled;
}

bool mcu_load_busy(struct mcu_load_time before, struct mcu_load_time after,
                   uint16_t *permille)
{
    const uint32_t span = after.wall_cycles - before.wall_cycles;
    const uint32_t idle_span = after.idle_cycles - before.idle_cycles;
    if (span < 1000u || idle_span > span) return false;
    const uint64_t scaled = (uint64_t)(span - idle_span) * 1000u;
    *permille = (uint16_t)((scaled + span / 2u) / span);
    return true;
}
