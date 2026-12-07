#include "microtime.h"
#include "board.h"
#include "reg.h"
void microtime_init(void)
{
    MMIO32(0xe000edfc) |= 1u << 24; /* DEMCR.TRCENA */
    MMIO32(0xe0001004) = 0;
    MMIO32(0xe0001000) |= 1u;       /* DWT.CYCCNTENA; do not touch SysTick */
}
uint32_t microtime_cycles(void) { return MMIO32(0xe0001004); }
bool microtime_delay_us(uint32_t us)
{
    if (us > 10000u) return false;
    uint32_t start = microtime_cycles(), cycles = us * (BOARD_CPU_HZ / 1000000u);
    uint32_t guard = cycles * 8u + 1000u;
    while ((uint32_t)(microtime_cycles() - start) < cycles) {
        if (--guard == 0) return false; /* DWT disabled/stuck: fail, never hang */
    }
    return true;
}
