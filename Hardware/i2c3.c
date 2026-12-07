#include "i2c3.h"
#include "board_clock.h"
#include "microtime.h"
#include "reg.h"

#define RCC_AHB1ENR MMIO32(0x40023830u)
#define RCC_APB1RSTR MMIO32(0x40023820u)
#define RCC_APB1ENR MMIO32(0x40023840u)
#define I2C3_CR1 MMIO32(0x40005c00u)
#define I2C3_CR2 MMIO32(0x40005c04u)
#define I2C3_OAR1 MMIO32(0x40005c08u)
#define I2C3_DR MMIO32(0x40005c10u)
#define I2C3_SR1 MMIO32(0x40005c14u)
#define I2C3_SR2 MMIO32(0x40005c18u)
#define I2C3_CCR MMIO32(0x40005c1cu)
#define I2C3_TRISE MMIO32(0x40005c20u)

enum {
    SCL_PORT = 0x40020000u, SCL_PIN = 8u,
    SDA_PORT = 0x40020800u, SDA_PIN = 9u,
    I2C3_CLOCK = 1u << 23,
    I2C_PE = 1u << 0, I2C_START = 1u << 8, I2C_STOP = 1u << 9,
    I2C_SB = 1u << 0, I2C_ADDR = 1u << 1, I2C_BTF = 1u << 2,
    I2C_TXE = 1u << 7, I2C_AF = 1u << 10, I2C_ERRORS = 15u << 8,
    I2C_MASTER = 1u << 0, I2C_BUSY = 1u << 1,
    I2C_BUS_HZ = 100000u,
    I2C_TIMEOUT_CYCLES = BOARD_CPU_HZ / 40u /* 25 ms per transaction */
};

/* board_init leaves APB1 at the HSI frequency with a prescaler of 1. */
STATIC_ASSERT(BOARD_PCLK1_HZ % (2u * I2C_BUS_HZ) == 0u, i2c3_integer_ccr);

volatile uint32_t g_i2c3_bus_clears;

static void set_mode(uintptr_t port, unsigned pin, unsigned mode)
{
    const unsigned shift = 2u * pin;
    MMIO32(port) = (MMIO32(port) & ~(3u << shift)) | (mode << shift);
}

static void configure_line(uintptr_t port, unsigned pin)
{
    const unsigned mode_shift = pin * 2u;
    const unsigned af_shift = (pin - 8u) * 4u;
    MMIO32(port + 0x04u) |= 1u << pin;
    MMIO32(port + 0x08u) = (MMIO32(port + 0x08u) & ~(3u << mode_shift)) |
                          (1u << mode_shift);
    MMIO32(port + 0x0cu) &= ~(3u << mode_shift); /* Module supplies the pull-ups. */
    MMIO32(port + 0x24u) = (MMIO32(port + 0x24u) & ~(15u << af_shift)) |
                          (4u << af_shift);
    set_mode(port, pin, 2u);
}

static bool line_high(uintptr_t port, unsigned pin)
{
    return (MMIO32(port + 0x10u) & (1u << pin)) != 0u;
}

static void release_line(uintptr_t port, unsigned pin, bool released)
{
    MMIO32(port + 0x18u) = 1u << (released ? pin : pin + 16u);
}

static void recover_display_bus(void)
{
    if (line_high(SDA_PORT, SDA_PIN) || !line_high(SCL_PORT, SCL_PIN)) return;

    /* The panel can stay powered through an MCU reset during a write. */
    release_line(SDA_PORT, SDA_PIN, true);
    release_line(SCL_PORT, SCL_PIN, true);
    set_mode(SDA_PORT, SDA_PIN, 1u);
    set_mode(SCL_PORT, SCL_PIN, 1u);

    for (unsigned pulse = 0; pulse < 9u && !line_high(SDA_PORT, SDA_PIN); ++pulse) {
        release_line(SCL_PORT, SCL_PIN, false);
        const bool waited_low = microtime_delay_us(5u);
        release_line(SCL_PORT, SCL_PIN, true);
        if (!waited_low || !microtime_delay_us(5u) || !line_high(SCL_PORT, SCL_PIN)) break;
    }

    if (line_high(SDA_PORT, SDA_PIN) && line_high(SCL_PORT, SCL_PIN)) {
        /* Drive SDA low while SCL is low, then generate STOP. */
        release_line(SCL_PORT, SCL_PIN, false);
        release_line(SDA_PORT, SDA_PIN, false);
        const bool waited_low = microtime_delay_us(5u);
        release_line(SCL_PORT, SCL_PIN, true);
        const bool stop_clock = waited_low && microtime_delay_us(5u) && line_high(SCL_PORT, SCL_PIN);
        release_line(SDA_PORT, SDA_PIN, true);
        if (stop_clock && microtime_delay_us(5u) && line_high(SDA_PORT, SDA_PIN))
            ++g_i2c3_bus_clears;
    }

    set_mode(SDA_PORT, SDA_PIN, 2u);
    set_mode(SCL_PORT, SCL_PIN, 2u);
}

void i2c3_init(void)
{
    RCC_AHB1ENR |= (1u << 0) | (1u << 2);
    RCC_APB1ENR |= I2C3_CLOCK;
    (void)RCC_AHB1ENR;
    (void)RCC_APB1ENR;
    RCC_APB1RSTR |= I2C3_CLOCK;
    RCC_APB1RSTR &= ~I2C3_CLOCK;
    configure_line(SCL_PORT, SCL_PIN);
    configure_line(SDA_PORT, SDA_PIN);
    recover_display_bus();
    /* APB1 42 MHz: FREQ 42, CCR 210 (exactly 100 kHz), TRISE 43 (1000 ns). */
    I2C3_CR2 = BOARD_I2C_FREQ_MHZ;
    I2C3_OAR1 = 1u << 14; /* RM0368 requires bit 14 to be set. */
    I2C3_CCR = BOARD_I2C_STD_CCR(I2C_BUS_HZ);
    I2C3_TRISE = BOARD_I2C_STD_TRISE;
    I2C3_CR1 = I2C_PE;
}

static bool within_deadline(uint32_t start)
{
    return (uint32_t)(microtime_cycles() - start) < I2C_TIMEOUT_CYCLES;
}

static bool wait_bus_idle(uint32_t start)
{
    for (uint32_t guard = I2C_TIMEOUT_CYCLES; guard && within_deadline(start); --guard) {
        if (!(I2C3_SR2 & I2C_BUSY) && !(I2C3_CR1 & I2C_STOP)) return true;
    }
    return false;
}

static enum bus_result wait_status(uint32_t mask, uint32_t start)
{
    /* DWT gives a wall-clock deadline even when higher priorities preempt this task. */
    for (uint32_t guard = I2C_TIMEOUT_CYCLES; guard && within_deadline(start); --guard) {
        uint32_t status = I2C3_SR1;
        if (status & I2C_AF) return BUS_NACK;
        if (status & I2C_ERRORS) return BUS_STUCK;
        if ((status & mask) == mask) return BUS_OK;
    }
    return BUS_TIMEOUT;
}

static enum bus_result send(uint8_t byte, uint32_t start)
{
    enum bus_result result = wait_status(I2C_TXE, start);
    if (result == BUS_OK) I2C3_DR = byte;
    return result;
}

enum bus_result i2c3_write(uint8_t address, uint8_t control,
                           const uint8_t *data, size_t length)
{
    if (address > 0x7fu || !data || !length || length > I2C3_MAX_PAYLOAD) return BUS_ARGUMENT;

    uint32_t start = microtime_cycles();
    if (!wait_bus_idle(start)) return BUS_STUCK;

    I2C3_CR1 |= I2C_START;
    enum bus_result result = wait_status(I2C_SB, start);
    if (result == BUS_OK) {
        I2C3_DR = (uint32_t)address << 1;
        result = wait_status(I2C_ADDR, start);
    }
    if (result == BUS_OK) {
        (void)I2C3_SR2; /* SR1 read in wait_status followed by SR2 clears ADDR. */
        result = send(control, start);
    }
    for (size_t i = 0; i < length && result == BUS_OK; ++i) {
        result = send(data[i], start);
    }
    if (result == BUS_OK) result = wait_status(I2C_BTF, start);

    if (I2C3_SR2 & I2C_MASTER) I2C3_CR1 |= I2C_STOP;
    if (result != BUS_OK) I2C3_SR1 &= ~I2C_ERRORS;
    return result;
}
