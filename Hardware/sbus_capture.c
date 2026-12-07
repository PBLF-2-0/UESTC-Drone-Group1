#include "sbus.h"
#include "board_clock.h"
#include "reg.h"
#include "ucos_ii.h"

#define TIM2_BASE 0x40000000u
#define TIM2_REG(offset) MMIO32(TIM2_BASE + (offset))
#define DMA1_HISR MMIO32(0x40026004u)
#define DMA1_HIFCR MMIO32(0x4002600cu)
#define DMA1_S6CR MMIO32(0x400260a0u)
#define DMA1_S6NDTR MMIO32(0x400260a4u)
#define DMA1_S6PAR MMIO32(0x400260a8u)
#define DMA1_S6M0AR MMIO32(0x400260acu)
#define DMA1_S6FCR MMIO32(0x400260b4u)

enum { CAPTURES = 512, TRANSFER_COMPLETE = 1u << 21, HALF_COMPLETE = 1u << 20,
       DMA_ERRORS = (1u << 16) | (1u << 18) | (1u << 19) };
static volatile uint32_t captures[CAPTURES];
static struct sbus_decoder decoder;
static unsigned consumed;
static uint32_t overruns;
static struct rc_hold hold;

static void start_capture(void)
{
    DMA1_HIFCR = DMA_ERRORS | TRANSFER_COMPLETE | HALF_COMPLETE;
    TIM2_REG(0x10) = 0;
    DMA1_S6NDTR = CAPTURES;
    DMA1_S6PAR = TIM2_BASE + 0x38u; /* TIM2_CCR2 */
    DMA1_S6M0AR = (uint32_t)(uintptr_t)captures;
    DMA1_S6FCR = 0;
    /* TIM2_CH2 / DMA1 Stream6 Channel3. Circular, increment memory, 32-bit captures. */
    DMA1_S6CR = (3u << 25) | (1u << 16) | (2u << 13) | (2u << 11) |
                (1u << 10) | (1u << 8) | 1u;
}

static void gpio_configure(void)
{
    MMIO32(0x40023830u) |= 1u | (1u << 21); /* GPIOA and DMA1 */
    (void)MMIO32(0x40023830u);
    MMIO32(0x40020000u) = (MMIO32(0x40020000u) & ~(3u << 2)) | (2u << 2);
    MMIO32(0x4002000cu) = (MMIO32(0x4002000cu) & ~(3u << 2)) | (2u << 2);
    MMIO32(0x40020020u) = (MMIO32(0x40020020u) & ~(15u << 4)) | (1u << 4);
}

void sbus_capture_start(void)
{
    decoder = (struct sbus_decoder){0};
    consumed = 0;
    overruns = 0;
    hold = (struct rc_hold){0};
    gpio_configure();
    MMIO32(0x40023840u) |= 1u;
    (void)MMIO32(0x40023840u);
    TIM2_REG(0x00) = 0u;
    TIM2_REG(0x28) = BOARD_TIM_PSC_1MHZ(BOARD_TIMCLK1_HZ); /* 83: still 1 us ticks */
    TIM2_REG(0x2c) = UINT32_MAX;
    /* CC2S = TI2; input filter IC2F = 8: f_DTS/8, N = 6, about 570 ns at the
     * 84 MHz timer clock. An SBUS bit is 10 us, so 0.57 us rejects glitches
     * while passing every valid edge cleanly. */
    TIM2_REG(0x18) = (1u << 8) | (8u << 12);
    TIM2_REG(0x20) = (1u << 7) | (1u << 5) | (1u << 4); /* Both edges of TI2. */
    TIM2_REG(0x14) = 1u;
    start_capture();
    TIM2_REG(0x0c) = 1u << 10; /* CC2DE, no per-edge interrupt. */
    TIM2_REG(0x00) = 1u;
}

bool sbus_capture_stop(void)
{
    DMA1_S6CR &= ~1u;
    for (unsigned attempt = 0; attempt < 32u * BOARD_POLL_SCALE; ++attempt) {
        if (!(DMA1_S6CR & 1u)) {
            DMA1_HIFCR = DMA_ERRORS | TRANSFER_COMPLETE | HALF_COMPLETE;
            return true;
        }
    }
    return false;
}

struct rc_snapshot sbus_capture_snapshot(void)
{
    const uint32_t time = TIM2_REG(0x24);
    uint32_t status = DMA1_HISR;
    unsigned produced = (CAPTURES - DMA1_S6NDTR) % CAPTURES;
    const uint32_t latest = DMA1_HISR;
    if ((status ^ latest) & TRANSFER_COMPLETE)
        produced = (CAPTURES - DMA1_S6NDTR) % CAPTURES;
    status |= latest;
    const unsigned waiting = (produced - consumed) & (CAPTURES - 1u);
    if ((status & DMA_ERRORS) || (TIM2_REG(0x10) & (1u << 10)) ||
        ((status & TRANSFER_COMPLETE) && produced >= consumed)) {
        ++overruns;
        sbus_reset_stream(&decoder);
        decoder.have_edge = false;
        consumed = produced;
        TIM2_REG(0x10) = ~(1u << 10);
        if (status & DMA_ERRORS) {
            if (sbus_capture_stop()) { consumed = 0; start_capture(); }
        }
    } else {
        unsigned count = waiting;
        while (count--) {
            sbus_edge(&decoder, captures[consumed]);
            consumed = (consumed + 1u) & (CAPTURES - 1u);
        }
        sbus_advance(&decoder, time - 3u);
    }
    DMA1_HIFCR = status & (TRANSFER_COMPLETE | HALF_COMPLETE | DMA_ERRORS);
    /* A corrupted frame, a capture overrun or a frame the receiver flags as lost
     * is not a link loss; see rc_hold_update. */
    return rc_hold_update(&hold, &decoder, overruns, OSTimeGet());
}

