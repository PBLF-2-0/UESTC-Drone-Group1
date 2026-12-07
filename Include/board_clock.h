#ifndef BOARD_CLOCK_H
#define BOARD_CLOCK_H
/* Register values of the clock tree and the peripheral dividers derived from
 * it (board.h). */
#include "board.h"

/* RCC_PLLCFGR fields (RM0368 6.3.2): PLLM[5:0], PLLN[14:6], PLLP[17:16]
 * (01 = /4), PLLSRC[22] (1 = HSE), PLLQ[27:24]. */
#define BOARD_PLL_N 168u
#define BOARD_PLL_P_BITS 1u /* /4 */
#define BOARD_PLL_Q 7u
#define BOARD_PLLCFGR_HSE ((BOARD_PLL_Q << 24) | (1u << 22) | (BOARD_PLL_P_BITS << 16) | (BOARD_PLL_N << 6) | (BOARD_HSE_HZ / 2000000u))
#define BOARD_PLLCFGR_HSI ((BOARD_PLL_Q << 24) | (BOARD_PLL_P_BITS << 16) | (BOARD_PLL_N << 6) | (BOARD_HSI_HZ / 2000000u))
#define BOARD_PLLCFGR_FIELDS 0x0f437fffu /* PLLQ, PLLSRC, PLLP, PLLN, PLLM; the rest is reserved */
/* FLASH_ACR (RM0368 3.4.1, table 6): 84 MHz at 2.7-3.6 V needs 2 wait
 * states; data cache, instruction cache and prefetch on (ART accelerator). */
#define BOARD_FLASH_LATENCY 2u
#define BOARD_FLASH_ACR ((1u << 10) | (1u << 9) | (1u << 8) | BOARD_FLASH_LATENCY)
/* RCC_CFGR: HPRE /1, PPRE1 /2 (bits 12:10 = 100), PPRE2 /1. */
#define BOARD_CFGR_PRESCALERS (4u << 10)
#define BOARD_CFGR_PRESCALER_MASK 0xfcf0u

/* USART, oversampling by 16: BRR = USARTDIV x 16 rounded (RM0368 19.3.4). */
#define BOARD_USART_BRR(pclk, baud) (((pclk) + (baud) / 2u) / (baud))
/* Timer prescaler for a 1 MHz count. */
#define BOARD_TIM_PSC_1MHZ(timclk) ((timclk) / 1000000u - 1u)
/* I2C (RM0368 18.6.8/18.6.9) on PCLK1: FREQ in MHz; fast mode DUTY=0:
 * Thigh = CCR, Tlow = 2 CCR; rise 300 ns (fast) or 1000 ns (standard). */
#define BOARD_I2C_FREQ_MHZ (BOARD_PCLK1_HZ / 1000000u)
#define BOARD_I2C_FAST_CCR(hz) (BOARD_PCLK1_HZ / (3u * (hz)))
#define BOARD_I2C_FAST_TRISE (BOARD_PCLK1_HZ * 3u / 10000000u + 1u)
#define BOARD_I2C_STD_CCR(hz) (BOARD_PCLK1_HZ / (2u * (hz)))
#define BOARD_I2C_STD_TRISE (BOARD_PCLK1_HZ / 1000000u + 1u)
/* ADC prescaler (ADC_CCR.ADCPRE = 3: PCLK2 / 8), at most 36 MHz (DS10086). */
#define BOARD_ADC_PRESCALER 8u
#define BOARD_ADC_HZ (BOARD_PCLK2_HZ / BOARD_ADC_PRESCALER)
#endif
