#ifndef SERIAL_H
#define SERIAL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
struct serial_stats { uint32_t tx_bytes, rx_bytes, tx_dropped, rx_dropped, errors; };
struct serial_rx_faults { uint32_t parity, framing, noise, overrun; };
/* Indexed by USART1, then USART6. One receive error may set multiple flags. */
extern volatile struct serial_rx_faults g_serial_rx_faults[2];
void serial_init(unsigned port, uint32_t baud);
bool serial_write(unsigned port, const char *data, size_t length);
bool serial_write_control(const char *data, size_t length);
bool serial_write_preview(const char *data, size_t length);
void serial_control_only(bool enabled);
bool serial_read(unsigned port, uint8_t *byte);
void serial_discard_rx(unsigned port);
struct serial_stats serial_get_stats(unsigned port);
/* USART1 DMA diagnostics: line-idle interrupts, transmit spans started,
 * receive and transmit DMA errors. */
struct serial_dma_stats { uint32_t idle, tx_spans, rx_errors, tx_errors; };
extern volatile struct serial_dma_stats g_serial1_dma;
void DMA2_Stream2_IRQHandler(void);
void DMA2_Stream7_IRQHandler(void);
/* Exclusive MTF-02P receive path. Disabling returns USART6 to RXNE interrupts. */
void serial6_route_rx_dma(bool enabled);
#endif
