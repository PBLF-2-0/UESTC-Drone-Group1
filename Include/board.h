#ifndef BOARD_H
#define BOARD_H
#include <stdbool.h>
#include <stdint.h>
#include "compiler.h"
/* Clock tree (RM0368 section 6).
 *
 * HSE 8 MHz / M 4 = 2 MHz VCO input (ST's recommended value, least jitter),
 * x N 168 = 336 MHz, / P 4 = 84 MHz SYSCLK, / Q 7 = 48 MHz. AHB /1,
 * APB1 /2 = 42 MHz (its 42 MHz limit), APB2 /1 = 84 MHz. Timers on APB1 run
 * at twice PCLK1 because its prescaler is not 1. If the crystal does not
 * start, the PLL takes HSI / 8 = the same 2 MHz, so every frequency below
 * stays identical; only the clock accuracy is HSI's (+-1 % at 25 C, up to
 * -4..+4 % over -10..85 C, DS10086). */
#define BOARD_HSE_HZ      8000000u
#define BOARD_HSI_HZ     16000000u
#define BOARD_SYSCLK_HZ  84000000u
#define BOARD_HCLK_HZ    BOARD_SYSCLK_HZ
#define BOARD_PCLK1_HZ   (BOARD_HCLK_HZ / 2u)
#define BOARD_PCLK2_HZ   BOARD_HCLK_HZ
#define BOARD_TIMCLK1_HZ (2u * BOARD_PCLK1_HZ) /* TIM2..5 */
#define BOARD_TIMCLK2_HZ BOARD_PCLK2_HZ        /* TIM1, TIM9..11 */
/* Core clock: DWT cycle counter, SysTick, every cycles-to-time conversion. */
#define BOARD_CPU_HZ     BOARD_HCLK_HZ
/* Loops bounded by a poll count (not by DWT time) were sized at 16 MHz with
 * -Og; at 84 MHz each poll is about 5x shorter, so such limits scale by this. */
#define BOARD_POLL_SCALE ((BOARD_CPU_HZ + BOARD_HSI_HZ - 1u) / BOARD_HSI_HZ)

/* Where SYSCLK comes from, decided once at boot (board_clock_init). */
enum board_clock_source {
    BOARD_CLOCK_HSI_ONLY = 0, /* PLL did not lock: still on HSI 16 MHz, every peripheral is wrong; live runs refused */
    BOARD_CLOCK_HSE_PLL = 1,  /* normal: crystal + PLL, 84 MHz */
    BOARD_CLOCK_HSI_PLL = 2   /* crystal did not start: HSI + PLL, 84 MHz, HSI accuracy */
};
struct board_clock_status {
    uint8_t source;        /* enum board_clock_source */
    uint8_t hse_tries;     /* HSE start attempts made */
    uint16_t hse_wait_us;  /* time until HSERDY (or the timeout) */
    uint32_t sysclk_hz;    /* actual SYSCLK */
    uint32_t pllcfgr;      /* RCC_PLLCFGR as read back */
    uint32_t flash_acr;    /* FLASH_ACR as read back */
};
extern volatile struct board_clock_status g_board_clock;
/* Called first in board_init, before any peripheral is set up. */
void board_clock_init(void);

/* Board status LED and user button: LD2 = PA5 active high, B1 = PC13 active low. */
void board_init(void);
void board_led_write(bool on);
bool board_button_pressed(void);
#if defined(ENABLE_DIRECT_MOTOR_KEYS) && ENABLE_DIRECT_MOTOR_KEYS
uint8_t board_motor_keys(void);
#endif
#endif
