/* Clock tree bring-up (board.h, board_clock.h). Runs before any peripheral,
 * starting from the reset clock HSI 16 MHz. */
#include "board_clock.h"
#include "reg.h"

#define RCC_CR      MMIO32(0x40023800u)
#define RCC_PLLCFGR MMIO32(0x40023804u)
#define RCC_CFGR    MMIO32(0x40023808u)
#define RCC_APB1ENR MMIO32(0x40023840u)
#define PWR_CR      MMIO32(0x40007000u)
#define FLASH_ACR   MMIO32(0x40023c00u)
#define DEMCR       MMIO32(0xe000edfcu)
#define DWT_CTRL    MMIO32(0xe0001000u)
#define DWT_CYCCNT  MMIO32(0xe0001004u)

enum {
    HSION = 1u, HSIRDY = 1u << 1, HSEON = 1u << 16, HSERDY = 1u << 17, HSEBYP = 1u << 18,
    CSSON = 1u << 19, PLLON = 1u << 24, PLLRDY = 1u << 25,
    SW_MASK = 3u, SW_PLL = 2u, SWS_SHIFT = 2u,
    /* HSE start-up: 2 ms typical (DS10086 HSE oscillator table); ST's HAL
     * waits HSE_STARTUP_TIMEOUT = 100 ms. PLL lock: 200 us at most. */
    HSE_TIMEOUT_US = 100000u, PLL_TIMEOUT_US = 2000u,
    /* The busy-waits below run on HSI 16 MHz; a poll guard covers a DWT that
     * does not count (no debug clock), so nothing can hang here. */
    HSI_CYCLES_PER_US = BOARD_HSI_HZ / 1000000u
};

volatile struct board_clock_status g_board_clock;

/* Waits until (reg & mask) == mask; returns the microseconds it took, or
 * UINT32_MAX after limit_us. */
static uint32_t wait_set(volatile uint32_t *reg, uint32_t mask, uint32_t limit_us)
{
    const uint32_t start = DWT_CYCCNT;
    for (uint32_t guard = limit_us * HSI_CYCLES_PER_US; guard; --guard) {
        if ((*reg & mask) == mask) return (DWT_CYCCNT - start) / HSI_CYCLES_PER_US;
        if ((DWT_CYCCNT - start) / HSI_CYCLES_PER_US >= limit_us) break;
    }
    return (*reg & mask) == mask ? limit_us : UINT32_MAX;
}

static bool start_pll(uint32_t pllcfgr)
{
    RCC_CR &= ~PLLON;
    while (RCC_CR & PLLRDY) { } /* stops within a few HSI cycles */
    /* Reserved bits keep their reset value (RM0368 6.3.2). */
    RCC_PLLCFGR = (RCC_PLLCFGR & ~BOARD_PLLCFGR_FIELDS) | pllcfgr;
    RCC_CR |= PLLON;
    return wait_set(&RCC_CR, PLLRDY, PLL_TIMEOUT_US) != UINT32_MAX;
}

void board_clock_init(void)
{
    struct board_clock_status s = {.source = BOARD_CLOCK_HSI_ONLY, .sysclk_hz = BOARD_HSI_HZ};
    /* Run from HSI while the tree is changed (it already is after reset). */
    RCC_CR |= HSION;
    while (!(RCC_CR & HSIRDY)) { }
    RCC_CFGR &= ~SW_MASK;
    while ((RCC_CFGR >> SWS_SHIFT) & 3u) { }
    DEMCR |= 1u << 24;                 /* TRCENA: DWT for the timeouts */
    DWT_CTRL |= 1u;                    /* CYCCNTENA */
    /* VOS can only change with the PLL off (RM0368 5.4.1). Scale 2 is the
     * 84 MHz setting, also its reset value; written once explicitly. */
    RCC_APB1ENR |= 1u << 28;           /* PWREN */
    (void)RCC_APB1ENR;
    PWR_CR = (PWR_CR & ~(3u << 14)) | (2u << 14);
    /* Crystal: HSEON without HSEBYP (X1 is a crystal, not an oscillator). */
    RCC_CR &= ~(HSEBYP | CSSON);
    RCC_CR |= HSEON;
    s.hse_tries = 1u;
    const uint32_t hse_us = wait_set(&RCC_CR, HSERDY, HSE_TIMEOUT_US);
    s.hse_wait_us = (uint16_t)(hse_us > 65535u ? 65535u : hse_us);
    bool locked = false;
    if (hse_us != UINT32_MAX) {
        locked = start_pll(BOARD_PLLCFGR_HSE);
        if (locked) s.source = BOARD_CLOCK_HSE_PLL;
    }
    if (!locked) {
        /* No crystal (or a PLL that would not lock on it): the same PLL from
         * HSI / 8 gives the same 84 MHz. The station shows it; HSI's
         * accuracy is enough for every link here at room temperature. */
        RCC_CR &= ~HSEON;
        locked = start_pll(BOARD_PLLCFGR_HSI);
        if (locked) s.source = BOARD_CLOCK_HSI_PLL;
    }
    if (locked) {
        /* Wait states before the clock rises (RM0368 3.4.1), read back. */
        FLASH_ACR = BOARD_FLASH_ACR;
        while ((FLASH_ACR & 0xfu) != BOARD_FLASH_LATENCY) { }
        RCC_CFGR = (RCC_CFGR & ~BOARD_CFGR_PRESCALER_MASK) | BOARD_CFGR_PRESCALERS;
        RCC_CFGR = (RCC_CFGR & ~SW_MASK) | SW_PLL;
        while (((RCC_CFGR >> SWS_SHIFT) & 3u) != SW_PLL) { }
        s.sysclk_hz = BOARD_SYSCLK_HZ;
    }
    /* Clock security system left disabled so a transient crystal glitch does
     * not trigger an unrecoverable NMI panic mid-flight. */
    s.pllcfgr = RCC_PLLCFGR;
    s.flash_acr = FLASH_ACR;
    g_board_clock = s;
}
