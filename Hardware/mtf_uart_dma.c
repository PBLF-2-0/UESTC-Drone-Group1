#include "mtf_uart_dma.h"
#include "reg.h"
#include "board.h"
#include "serial.h"
#include "ucos_ii.h"
#include "microtime.h"

#define RCC_AHB1ENR MMIO32(0x40023830u)
#define DMA2_LISR MMIO32(0x40026400u)
#define DMA2_LIFCR MMIO32(0x40026408u)
#define DMA2_S1CR MMIO32(0x40026428u)
#define DMA2_S1NDTR MMIO32(0x4002642cu)
#define DMA2_S1PAR MMIO32(0x40026430u)
#define DMA2_S1M0AR MMIO32(0x40026434u)
#define DMA2_S1FCR MMIO32(0x4002643cu)
#define USART6_SR MMIO32(0x40011400u)
#define USART6_DR_ADDRESS 0x40011404u

enum {
    RING_BYTES=512u, RING_MASK=RING_BYTES-1u,
    /* A lap takes 44.4 ms at 115200 8N1. Leave margin for tick quantization. */
    POLL_GUARD_MS=40u, DMA_STATE_LIMIT=64u*BOARD_POLL_SCALE, /* sized at 16 MHz */ MAX_RECOVERY_ATTEMPTS=2u,
    STREAM_ENABLE=1u, STREAM_FLAGS=0xf40u, STREAM_ERRORS=0x340u, STREAM_TC=0x800u,
    UART_RECEIVE_ERRORS=15u
};

static volatile uint8_t dma_ring[RING_BYTES];
static unsigned producer, consumer, recovery_attempts;
/* Idle marks: ring position (bytes written by the DMA, mod RING_BYTES) when
 * the line went idle, with its time. Written in the USART6 interrupt. */
static struct { uint16_t position; uint32_t tick, cycles; } idle[MTF_IDLE_MARKS];
static volatile unsigned idle_head, idle_count;
static uint32_t last_poll, uart_errors;
volatile struct mtf_dma_stats g_mtf_dma;

static bool start_rx(void)
{
    DMA2_S1CR &= ~STREAM_ENABLE;
    unsigned remaining=DMA_STATE_LIMIT;
    while ((DMA2_S1CR&STREAM_ENABLE) && remaining) --remaining;
    if (DMA2_S1CR&STREAM_ENABLE) return false;

    DMA2_LIFCR=STREAM_FLAGS;
    DMA2_S1PAR=USART6_DR_ADDRESS;
    DMA2_S1M0AR=(uint32_t)(uintptr_t)dma_ring;
    DMA2_S1NDTR=RING_BYTES;
    DMA2_S1FCR=0u; /* Direct mode, peripheral and memory byte accesses. */
    const uint32_t configuration=(5u<<25)|(1u<<16)|(1u<<10)|(1u<<8);
    DMA2_S1CR=configuration;
    DMA2_S1CR=configuration|STREAM_ENABLE;
    remaining=DMA_STATE_LIMIT;
    while (!(DMA2_S1CR&STREAM_ENABLE) && remaining) --remaining;
    if (!(DMA2_S1CR&STREAM_ENABLE)) {
        DMA2_S1CR=configuration;
        return false;
    }
    producer=consumer=0;
    idle_head=idle_count=0;
    last_poll=OSTimeGet();
    serial_discard_rx(6);
    serial6_route_rx_dma(true);
    return true;
}

void mtf_uart_dma_init(void)
{
    g_mtf_dma=(struct mtf_dma_stats){0};
    recovery_attempts=0u;
    uart_errors=serial_get_stats(6).errors;
    RCC_AHB1ENR|=1u<<22;
    (void)RCC_AHB1ENR;
    g_mtf_dma.active=start_rx();
    if (!g_mtf_dma.active) ++g_mtf_dma.irq_fallbacks;
}

static bool refresh(void)
{
    const uint32_t errors=serial_get_stats(6).errors;
    uint32_t flags=DMA2_LISR&STREAM_FLAGS;
    if (errors!=uart_errors || (flags&STREAM_ERRORS) || !(DMA2_S1CR&STREAM_ENABLE)) {
        uart_errors=errors;
        serial6_route_rx_dma(false);
        if (recovery_attempts<MAX_RECOVERY_ATTEMPTS) {
            ++recovery_attempts;
            ++g_mtf_dma.restarts;
            if (start_rx()) return false;
        }
        DMA2_S1CR&=~STREAM_ENABLE;
        serial_discard_rx(6);
        g_mtf_dma.active=false;
        ++g_mtf_dma.irq_fallbacks;
        return false;
    }

    /* Let the USART ISR count and clear an error raised during a task snapshot. */
    if (USART6_SR&UART_RECEIVE_ERRORS) return false;
    unsigned position=(RING_BYTES-DMA2_S1NDTR)&RING_MASK;
    const uint32_t later_flags=DMA2_LISR&STREAM_FLAGS;
    if ((later_flags^flags)&STREAM_TC) position=(RING_BYTES-DMA2_S1NDTR)&RING_MASK;
    flags=later_flags;
    if (flags&STREAM_ERRORS) return false;
    const uint32_t now=OSTimeGet();
    const unsigned added=(position-producer)&RING_MASK;
    const unsigned waiting=(producer-consumer)&RING_MASK;
    const bool missed_lap=(flags&STREAM_TC) && position>=producer;
    const uint32_t elapsed=now-last_poll;
    if (elapsed>g_mtf_dma.max_poll_ms) g_mtf_dma.max_poll_ms=elapsed;
    /* The parser timestamps consumption. After a long pause even intact
       queued frames could appear newly received, so discard the backlog. */
    const bool late_data=elapsed>=POLL_GUARD_MS &&
                         (waiting || added || (flags&STREAM_TC));
    if (flags) DMA2_LIFCR=flags;
    producer=position;
    last_poll=now;
    if (missed_lap || late_data || waiting+added>=RING_BYTES) {
        if (missed_lap) ++g_mtf_dma.wrapped_laps;
        else if (late_data) ++g_mtf_dma.late_discards;
        else ++g_mtf_dma.queue_overflows;
        consumer=producer;
        return false;
    }
    g_mtf_dma.bytes+=added;
    if (added) recovery_attempts=0u;
    return true;
}

void serial6_idle(void)
{
    /* Interrupt context, interrupts of the kernel's range masked by the
     * caller's OSIntEnter section are not needed: only this handler writes
     * the slots, the task reads them inside a critical section. */
    const uint32_t cycles=microtime_cycles();
    const unsigned position=(RING_BYTES-DMA2_S1NDTR)&RING_MASK;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    if (idle_count==MTF_IDLE_MARKS) { idle_head=(idle_head+1u)%MTF_IDLE_MARKS; --idle_count; ++g_mtf_dma.idle_overflows; }
    const unsigned slot=(idle_head+idle_count)%MTF_IDLE_MARKS;
    idle[slot].position=(uint16_t)position; idle[slot].tick=OSTimeGet(); idle[slot].cycles=cycles;
    ++idle_count; ++g_mtf_dma.idle_marks;
    OS_EXIT_CRITICAL();
}

/* Caller holds the critical section: the marks inside the taken span
 * [start, start + count) go out with their offset, stale ones are dropped,
 * later ones stay for the next take. */
static unsigned take_marks(unsigned start, size_t count, struct mtf_idle_mark *marks)
{
    unsigned n=0;
    while (idle_count) {
        const unsigned d=(idle[idle_head].position-start)&RING_MASK;
        if (d>count) break;
        if (d && marks && n<MTF_IDLE_MARKS)
            marks[n++]=(struct mtf_idle_mark){(uint16_t)d,idle[idle_head].tick,idle[idle_head].cycles};
        idle_head=(idle_head+1u)%MTF_IDLE_MARKS; --idle_count;
    }
    return n;
}

size_t mtf_uart_dma_take_marks(uint8_t *output, size_t limit, bool *gap,
                               struct mtf_idle_mark marks[MTF_IDLE_MARKS], unsigned *mark_count)
{
    if (mark_count) *mark_count=0;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    bool continuous=refresh();
    const unsigned start=consumer;
    size_t count=(producer-start)&RING_MASK;
    if (count>limit) count=limit;
    OS_EXIT_CRITICAL();

    if (continuous && count) {
        for (size_t i=0; i<count; ++i) output[i]=dma_ring[(start+i)&RING_MASK];
        OS_ENTER_CRITICAL();
        /* DMA stays live while copying. Publish only if nothing was overwritten. */
        continuous=refresh();
        if (continuous) {
            consumer=(start+count)&RING_MASK;
            const unsigned n=take_marks(start,count,marks);
            if (mark_count) *mark_count=n;
        }
        OS_EXIT_CRITICAL();
    }
    *gap=!continuous;
    if (!continuous) {
        OS_ENTER_CRITICAL();
        idle_head=idle_count=0; /* their positions no longer match the stream */
        OS_EXIT_CRITICAL();
        ++g_mtf_dma.gaps;
        return 0;
    }
    return count;
}

size_t mtf_uart_dma_take(uint8_t *output, size_t limit, bool *gap)
{
    return mtf_uart_dma_take_marks(output, limit, gap, 0, 0);
}
