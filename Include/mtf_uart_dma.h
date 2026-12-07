#ifndef MTF_UART_DMA_H
#define MTF_UART_DMA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct mtf_dma_stats {
    uint32_t bytes, gaps, restarts, irq_fallbacks;
    bool active;
    uint32_t max_poll_ms, wrapped_laps, late_discards, queue_overflows;
    uint32_t idle_marks, idle_overflows;
};
extern volatile struct mtf_dma_stats g_mtf_dma;

/* USART6 must first be initialized at 115200, 8N1. MTF task only. */
void mtf_uart_dma_init(void);
size_t mtf_uart_dma_take(uint8_t *output, size_t limit, bool *gap);
/* End of a received burst (USART6 IDLE interrupt):
 * offset = bytes of the taken output up to and including the burst's last
 * byte; tick (ms) and cycles (DWT) when the line went idle, one character
 * (87 us) after that byte. */
struct mtf_idle_mark { uint16_t offset; uint32_t tick, cycles; };
enum { MTF_IDLE_MARKS = 8u };
size_t mtf_uart_dma_take_marks(uint8_t *output, size_t limit, bool *gap,
                               struct mtf_idle_mark marks[MTF_IDLE_MARKS], unsigned *mark_count);
/* USART6 interrupt, IDLE in DMA mode (usart1.c). */
void serial6_idle(void);

#endif
