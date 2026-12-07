#include "ppm.h"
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

enum { CAPTURES = 256u, TRANSFER_COMPLETE = 1u << 21, HALF_COMPLETE = 1u << 20,
       DMA_ERRORS = (1u << 16) | (1u << 18) | (1u << 19) };
static volatile uint32_t captures[CAPTURES];
static struct ppm_decoder decoder;
static unsigned consumed;
static uint32_t overruns;

bool rc_fresh(uint32_t now, uint32_t last_frame, bool have_frame)
{
    return have_frame && (now - last_frame) <= RC_TIMEOUT_MS;
}

void ppm_reset(struct ppm_decoder *d)
{
    d->have_edge = false;
    d->synced = false;
    d->bad_frame = false;
    d->count = 0u;
}

void ppm_edge(struct ppm_decoder *d, uint32_t tick_us, uint32_t now_ms)
{
    if (!d->have_edge) {
        d->last_edge = tick_us;
        d->have_edge = true;
        return;
    }
    const uint32_t dt = tick_us - d->last_edge;
    d->last_edge = tick_us;
    if (dt >= PPM_SYNC_MIN_US) {
        if (d->synced && !d->bad_frame && d->count >= PPM_MIN_CHANNELS) {
            for (unsigned i = 0; i < PPM_MAX_CHANNELS; ++i)
                d->channels[i] = i < d->count ? d->pending[i] : 0u;
            d->valid = true;
            d->last_frame_ms = now_ms;
            ++d->frames;
        } else if (d->synced && !d->bad_frame && d->count > 0u) {
            ++d->rejected;
        }
        d->synced = true;
        d->bad_frame = false;
        d->count = 0u;
        return;
    }
    if (!d->synced || d->bad_frame) return;
    if (dt < PPM_PULSE_MIN_US || dt > PPM_PULSE_MAX_US || d->count >= PPM_MAX_CHANNELS) {
        d->bad_frame = true;
        ++d->rejected;
        return;
    }
    uint32_t clamped = dt;
    if (clamped < PPM_CLAMP_MIN_US) clamped = PPM_CLAMP_MIN_US;
    if (clamped > PPM_CLAMP_MAX_US) clamped = PPM_CLAMP_MAX_US;
    d->pending[d->count++] = (uint16_t)clamped;
}

static void start_capture(void)
{
    DMA1_HIFCR = DMA_ERRORS | TRANSFER_COMPLETE | HALF_COMPLETE;
    TIM2_REG(0x10) = 0u;
    DMA1_S6NDTR = CAPTURES;
    DMA1_S6PAR = TIM2_BASE + 0x38u; /* TIM2_CCR2 */
    DMA1_S6M0AR = (uint32_t)(uintptr_t)captures;
    DMA1_S6FCR = 0u;
    /* TIM2_CH2 / DMA1 Stream6 Channel3: circular 32-bit rising-edge captures. */
    DMA1_S6CR = (3u << 25) | (1u << 16) | (2u << 13) | (2u << 11) |
                (1u << 10) | (1u << 8) | 1u;
}

static void gpio_configure(void)
{
    MMIO32(0x40023830u) |= 1u | (1u << 21); /* GPIOA and DMA1 */
    (void)MMIO32(0x40023830u);
    /* PA1: AF1 (TIM2_CH2), pull-down so an unconnected pin stays idle low. */
    MMIO32(0x40020000u) = (MMIO32(0x40020000u) & ~(3u << 2)) | (2u << 2);
    MMIO32(0x4002000cu) = (MMIO32(0x4002000cu) & ~(3u << 2)) | (2u << 2);
    MMIO32(0x40020020u) = (MMIO32(0x40020020u) & ~(15u << 4)) | (1u << 4);
}

void ppm_capture_start(void)
{
    decoder = (struct ppm_decoder){0};
    consumed = 0u;
    overruns = 0u;
    gpio_configure();
    MMIO32(0x40023840u) |= 1u; /* TIM2 clock */
    (void)MMIO32(0x40023840u);
    TIM2_REG(0x00) = 0u;
    TIM2_REG(0x28) = BOARD_TIM_PSC_1MHZ(BOARD_TIMCLK1_HZ); /* 1 us ticks */
    TIM2_REG(0x2c) = UINT32_MAX;
    /* CC2S = TI2; input filter IC2F = 8 (~570 ns glitch rejection at 84 MHz). */
    TIM2_REG(0x18) = (1u << 8) | (8u << 12);
    TIM2_REG(0x20) = 1u << 4; /* Rising edge on TI2 only (CC2E=1, CC2P=0, CC2NP=0). */
    TIM2_REG(0x14) = 1u;
    start_capture();
    TIM2_REG(0x0c) = 1u << 10; /* CC2DE */
    TIM2_REG(0x00) = 1u;
}

bool ppm_capture_stop(void)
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

struct rc_snapshot ppm_capture_snapshot(void)
{
    const uint32_t now = OSTimeGet();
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
        ppm_reset(&decoder);
        consumed = produced;
        TIM2_REG(0x10) = ~(1u << 10);
        if (status & DMA_ERRORS) {
            if (ppm_capture_stop()) { consumed = 0u; start_capture(); }
        }
    } else {
        unsigned count = waiting;
        while (count--) {
            ppm_edge(&decoder, captures[consumed], now);
            consumed = (consumed + 1u) & (CAPTURES - 1u);
        }
    }
    DMA1_HIFCR = status & (TRANSFER_COMPLETE | HALF_COMPLETE | DMA_ERRORS);
    const bool fresh = rc_fresh(now, decoder.last_frame_ms, decoder.valid);
    struct rc_snapshot snap = {
        .frames = decoder.frames,
        .rejected = decoder.rejected,
        .overruns = overruns,
        .last_tick = decoder.last_frame_ms,
        .valid = fresh,
        .sbus_flags = 0u
    };
    if (fresh) {
        for (unsigned i = 0; i < PPM_MAX_CHANNELS; ++i)
            snap.channels[i] = decoder.channels[i];
    }
    return snap;
}
