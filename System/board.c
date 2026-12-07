#include "board.h"
/* Register offsets: STM32 RM0368 RCC and GPIO chapters. No HAL/C++ runtime. */
#define REG32(a) (*(volatile uint32_t *)(a))
#define RCC_AHB1ENR  REG32(0x40023830u)
#define GPIOA_MODER  REG32(0x40020000u)
#define GPIOA_OTYPER REG32(0x40020004u)
#define GPIOA_SPEED  REG32(0x40020008u)
#define GPIOA_PUPDR  REG32(0x4002000cu)
#define GPIOA_IDR    REG32(0x40020010u)
#define GPIOA_BSRR   REG32(0x40020018u)
#define GPIOC_MODER  REG32(0x40020800u)
#define GPIOC_PUPDR  REG32(0x4002080cu)
#define GPIOC_IDR    REG32(0x40020810u)
void board_init(void)
{
    /* HSE 8 MHz + PLL to 84 MHz, with automatic fallback to HSI + PLL. */
    board_clock_init();
    RCC_AHB1ENR |= (1u << 0) | (1u << 2);
    (void)RCC_AHB1ENR;
    board_led_write(false);
    GPIOA_OTYPER &= ~(1u << 5);
    GPIOA_SPEED &= ~(3u << 10);
    GPIOA_PUPDR &= ~(3u << 10);
    GPIOA_MODER = (GPIOA_MODER & ~(3u << 10)) | (1u << 10);
    GPIOC_MODER &= ~(3u << 26);
    GPIOC_PUPDR = (GPIOC_PUPDR & ~(3u << 26)) | (1u << 26);
#if defined(ENABLE_DIRECT_MOTOR_KEYS) && ENABLE_DIRECT_MOTOR_KEYS
    /* v3.1: SW6 (PC0) and SW7 (PC3) page the screen (status_ui.h): inputs
     * with the internal pull-up (no external one on the board), low pressed. */
    GPIOC_MODER &= ~(3u | (3u << 6));
    GPIOC_PUPDR = (GPIOC_PUPDR & ~(3u | (3u << 6))) | 1u | (1u << 6);
    GPIOA_MODER &= ~(3u << 30);
    GPIOA_PUPDR = (GPIOA_PUPDR & ~(3u << 30)) | (1u << 30);
#endif
}
void board_led_write(bool on) { GPIOA_BSRR = on ? (1u << 5) : (1u << 21); }
bool board_button_pressed(void) { return (GPIOC_IDR & (1u << 13)) == 0u; }
#if defined(ENABLE_DIRECT_MOTOR_KEYS) && ENABLE_DIRECT_MOTOR_KEYS
uint8_t board_motor_keys(void)
{
    /* Bit 0 USER (PC13), bit 1 SW6 (PC0), bit 2 SW7 (PC3), bit 3 SW8 (PA15). */
    const uint32_t pc = ~GPIOC_IDR;
    const uint32_t pa = ~GPIOA_IDR;
    return (uint8_t)(((pc >> 13) & 1u) | ((pc & 1u) << 1) | (((pc >> 3) & 1u) << 2) | (((pa >> 15) & 1u) << 3));
}
#endif
