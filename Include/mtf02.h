#ifndef MTF02_H
#define MTF02_H
#include "micolink.h"
#include "serial.h"
#include "mtf02_msp.h"
enum mtf02_protocol { MTF02_UNKNOWN, MTF02_MICOLINK, MTF02_MSP };
struct mtf02_diagnostics {
    struct micolink_stats protocol;
    struct serial_stats uart;
    struct mtf02_msp_stats msp;
    enum mtf02_protocol active_protocol;
    uint32_t poll_cycles, stack_free;
};
/* Visible for debugger inspection; application readers use snapshot functions. */
extern volatile struct micolink_sample g_mtf02;
extern volatile struct mtf02_msp_sample g_mtf02_msp;
extern volatile struct mtf02_diagnostics g_mtf02_diag;
/* Initialize once in the MTF task; USART6 has one RX consumer. Never transmits. */
void mtf02_init(void);
/* Call from one task every 5 ms. Bounded to 256 queued bytes per call. */
void mtf02_poll(uint32_t now_ms);
/* Single-consumer calibration queue, populated at full decoded flow rate. */
struct mtf02_flow_frame {
    /* range_ms, flow_ms: the end of the UART burst that carried the frame
     * (USART6 idle interrupt) when known, else the poll that read it (5 ms).
     * end_cycles: the DWT count of that idle interrupt, 0 when unknown. */
    uint32_t range_ms, flow_ms, sequence;
    int32_t range_mm, x, y;
    uint32_t sensor_ms;
    uint8_t protocol, quality, batch_count, batch_index, sensor_sequence;
    bool range_ok, flow_ok, timing_uncertain, have_sensor_clock;
    uint32_t end_cycles;
};
enum mtf02_nav_fault { MTF_NAV_UART=1, MTF_NAV_CRC=2, MTF_NAV_OVERFLOW=4 };
/* Navigation consumes complete physical flow frames in arrival order. A frame
 * newer than imu_ms remains queued. A discontinuity is reported before data. */
void mtf02_nav_capture(bool enabled);
bool mtf02_nav_frame(uint32_t imu_ms,struct mtf02_flow_frame *frame,unsigned *fault);
void mtf02_cal_capture(unsigned protocol);
bool mtf02_cal_frame(struct mtf02_flow_frame *frame, unsigned *fault);
/* Returns false until the first validated sensor frame. Check freshness separately. */
bool mtf02_read(struct micolink_sample *sample);
bool mtf02_read_msp(struct mtf02_msp_sample *sample);
struct mtf02_diagnostics mtf02_get_diagnostics(void);
#endif
