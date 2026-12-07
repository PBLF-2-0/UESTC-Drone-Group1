#include "spi3_flash_bus.h"
#include "reg.h"

#define RCC_AHB1ENR MMIO32(0x40023830u)
#define RCC_APB1ENR MMIO32(0x40023840u)
#define RCC_APB1RSTR MMIO32(0x40023820u)
#define SPI3_CR1 MMIO32(0x40003c00u)
#define SPI3_SR MMIO32(0x40003c08u)
#define SPI3_DR MMIO8(0x40003c0cu)

enum {
    GPIOB = 0x40020400u, GPIOC = 0x40020800u, CS_PIN = 7u,
    SPI3_CLOCK = 1u << 15, RXNE = 1u, TXE = 1u << 1, BSY = 1u << 7,
    /* A poll is at least about 5 cycles: 2048 polls >= 120 us at 84 MHz,
     * still far beyond a byte (0.76 us at 10.5 MHz). */
    SPI_FAULTS = (1u << 5) | (1u << 6), SPI_POLL_LIMIT = 2048u
};

static void configure_gpio(uintptr_t port, unsigned pin, unsigned mode, unsigned pull)
{
    const unsigned shift = 2u * pin;
    MMIO32(port + 0x04u) &= ~(1u << pin);
    MMIO32(port + 0x08u) = (MMIO32(port + 0x08u) & ~(3u << shift)) | (1u << shift);
    MMIO32(port + 0x0cu) = (MMIO32(port + 0x0cu) & ~(3u << shift)) | (pull << shift);
    if (mode == 2u) {
        const uintptr_t afr = port + 0x20u + (pin / 8u) * 4u;
        const unsigned af_shift = (pin % 8u) * 4u;
        MMIO32(afr) = (MMIO32(afr) & ~(15u << af_shift)) | (6u << af_shift);
    }
    MMIO32(port) = (MMIO32(port) & ~(3u << shift)) | (mode << shift);
}

static void reset_spi(void)
{
    RCC_APB1RSTR |= SPI3_CLOCK;
    RCC_APB1RSTR &= ~SPI3_CLOCK;
    /* Mode 0, 8-bit master, software NSS high. APB1 42 MHz / 4 = 10.5 MHz,
     * well within W25Q128JV Read Data (50 MHz) and Fast Read (133 MHz) limits. */
    SPI3_CR1 = (1u << 9) | (1u << 8) | (1u << 6) | (1u << 3) | (1u << 2);
}

void spi3_flash_init(void)
{
    RCC_AHB1ENR |= (1u << 1) | (1u << 2);
    RCC_APB1ENR |= SPI3_CLOCK;
    (void)RCC_AHB1ENR;
    (void)RCC_APB1ENR;
    MMIO32(GPIOB + 0x18u) = 1u << CS_PIN;
    configure_gpio(GPIOB, CS_PIN, 1u, 1u);
    reset_spi();
    configure_gpio(GPIOC, 10u, 2u, 0u);
    configure_gpio(GPIOC, 11u, 2u, 1u);
    configure_gpio(GPIOB, 5u, 2u, 0u);
}

static bool wait_status(uint32_t mask, uint32_t expected)
{
    /* A byte clocks in 0.76 us. Count polls so preemption cannot consume the budget. */
    for (unsigned guard = SPI_POLL_LIMIT; guard; --guard) {
        const uint32_t status = SPI3_SR;
        if (status & SPI_FAULTS) return false;
        if ((status & mask) == expected) return true;
    }
    return false;
}

void spi3_flash_select(void) { MMIO32(GPIOB + 0x18u) = 1u << (CS_PIN + 16u); }

bool spi3_flash_exchange(uint8_t output, uint8_t *input)
{
    if (!wait_status(TXE, TXE)) return false;
    SPI3_DR = output;
    if (!wait_status(RXNE, RXNE)) return false;
    const uint8_t received = SPI3_DR;
    if (input) *input = received;
    return true;
}

bool spi3_flash_release(void)
{
    const bool idle = wait_status(TXE | BSY | RXNE, TXE);
    MMIO32(GPIOB + 0x18u) = 1u << CS_PIN;
    if (!idle) reset_spi();
    return idle;
}
