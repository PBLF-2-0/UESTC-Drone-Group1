#include "mtf02.h"
#include "mtf_uart_dma.h"
#include "ucos_ii.h"

#ifndef MTF_USART6_DMA
#define MTF_USART6_DMA 1
#endif

static struct micolink_parser parser;
static struct mtf02_msp_parser msp;
static struct serial_stats previous_uart;
enum { CAL_QUEUE=12 };
static struct mtf02_flow_frame cal_queue[CAL_QUEUE];
static volatile unsigned cal_protocol;
static unsigned cal_read, cal_write, cal_published, cal_fault;
static struct mtf02_flow_frame nav_queue[CAL_QUEUE];
static volatile bool nav_enabled;
static unsigned nav_read, nav_write, nav_published, nav_fault;

void mtf02_nav_capture(bool enabled)
{
    if (enabled==nav_enabled) return;
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    nav_read=nav_write=nav_published=nav_fault=0;
    nav_enabled=enabled;
    OS_EXIT_CRITICAL();
}

static void nav_discontinuity(unsigned fault)
{
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    if(nav_enabled) { nav_read=nav_published=nav_write; nav_fault|=fault; }
    OS_EXIT_CRITICAL();
}

bool mtf02_nav_frame(uint32_t imu_ms,struct mtf02_flow_frame *frame,unsigned *fault)
{
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    *fault=nav_fault; nav_fault=0;
    const bool ready=!*fault && nav_read!=nav_published &&
                     (int32_t)(imu_ms-nav_queue[nav_read].flow_ms)>=0;
    if(ready) { *frame=nav_queue[nav_read]; nav_read=(nav_read+1u)%CAL_QUEUE; }
    OS_EXIT_CRITICAL(); return ready;
}

void mtf02_cal_capture(unsigned protocol)
{
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    cal_protocol=protocol; cal_read=cal_write=cal_published=cal_fault=0;
    OS_EXIT_CRITICAL();
}
static void capture_frame(struct mtf02_flow_frame frame)
{
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    if(nav_enabled) {
        const unsigned next=(nav_write+1u)%CAL_QUEUE;
        if(next==nav_read) {
            nav_read=nav_published=nav_write; nav_fault|=MTF_NAV_OVERFLOW;
        }
        if(nav_read!=nav_write) {
            struct mtf02_flow_frame *previous=&nav_queue[(nav_write+CAL_QUEUE-1u)%CAL_QUEUE];
            if(previous->flow_ms==frame.flow_ms) {
                previous->timing_uncertain=true; frame.timing_uncertain=true;
            }
        }
        nav_queue[nav_write]=frame; nav_write=next;
    }
    if(cal_protocol) {
        const unsigned next=(cal_write+1u)%CAL_QUEUE;
        if(next==cal_read) cal_fault|=MTF_NAV_OVERFLOW;
        else { cal_queue[cal_write]=frame; cal_write=next; }
    }
    OS_EXIT_CRITICAL();
}
/* All frames from a single drain share its capture timestamp. Publish the
 * complete groups, so a consumer cannot mistake the first frame for a
 * single exposure or infer an intermediate timestamp. Caller holds the lock. */
static void publish_cal(void)
{
    unsigned first=cal_published;
    while(first!=cal_write) {
        unsigned end=(first+1u)%CAL_QUEUE, count=1;
        while(end!=cal_write && cal_queue[first].flow_ms==cal_queue[end].flow_ms &&
              cal_queue[first].protocol==cal_queue[end].protocol) {
            ++count; end=(end+1u)%CAL_QUEUE;
        }
        for(unsigned i=0;i<count;i++) {
            cal_queue[first].batch_count=count; cal_queue[first].batch_index=i;
            first=(first+1u)%CAL_QUEUE;
        }
    }
    cal_published=cal_write;
}
bool mtf02_cal_frame(struct mtf02_flow_frame *frame,unsigned *fault)
{
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    *fault=cal_fault; cal_fault=0;
    const bool ready=!*fault && cal_read!=cal_published;
    if(ready) { *frame=cal_queue[cal_read]; cal_read=(cal_read+1u)%CAL_QUEUE; }
    OS_EXIT_CRITICAL();
    return ready;
}
volatile struct micolink_sample g_mtf02;
volatile struct mtf02_msp_sample g_mtf02_msp;
volatile struct mtf02_diagnostics g_mtf02_diag;
void mtf02_init(void)
{
    micolink_init(&parser); mtf02_msp_init(&msp);
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    g_mtf02=(struct micolink_sample){0};
    g_mtf02_diag=(struct mtf02_diagnostics){0};
    g_mtf02_msp=(struct mtf02_msp_sample){0};
    OS_EXIT_CRITICAL();
    serial_init(6,115200u); previous_uart=serial_get_stats(6);
#if MTF_USART6_DMA
    mtf_uart_dma_init();
#endif
}
void mtf02_poll(uint32_t now)
{
    struct micolink_sample sample;
    bool updated=false, msp_updated=false;
    enum mtf02_protocol active=g_mtf02_diag.active_protocol;
    struct serial_stats uart;
    const uint32_t mico_errors=parser.stats.checksum_errors+parser.stats.length_errors+parser.stats.timeouts;
    const uint32_t msp_errors=msp.stats.crc_errors+msp.stats.length_errors+msp.stats.timeouts;
    micolink_expire(&parser,now); mtf02_msp_expire(&msp,now);
    uint32_t msp_flow_sequence=msp.sample.flow_samples;
    uint8_t bytes[64];
    for (unsigned consumed=0;consumed<256u;) {
        bool lost;
        size_t count;
        struct mtf_idle_mark marks[MTF_IDLE_MARKS];
        unsigned mark_count=0;
        if (g_mtf_dma.active) {
            const unsigned remaining=256u-consumed;
            count=mtf_uart_dma_take_marks(bytes, remaining<sizeof bytes ? remaining : sizeof bytes, &lost,
                                          marks, &mark_count);
            if (!g_mtf_dma.active) previous_uart=serial_get_stats(6);
            /* An idle mark taken after this poll read the clock (the task
             * was preempted in between) is newer than "now": move "now" up to
             * it, so that every byte time stays monotonic and no frame looks
             * older than 200 ms through an unsigned wrap. */
            for (unsigned k=0;k<mark_count;++k)
                if ((int32_t)(marks[k].tick-now)>0) now=marks[k].tick;
        } else {
            /* Loss detection and dequeue form one operation in the IRQ path. */
            OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
            uart=serial_get_stats(6);
            lost=uart.errors!=previous_uart.errors || uart.rx_dropped!=previous_uart.rx_dropped;
            if (lost) {
                serial_discard_rx(6);
                previous_uart=uart;
            }
            count=serial_read(6,bytes) ? 1u : 0u;
            OS_EXIT_CRITICAL();
        }
        if (lost) {
            micolink_reset_stream(&parser); msp.used=0;
            if(cal_protocol) cal_fault|=MTF_NAV_UART;
            nav_discontinuity(MTF_NAV_UART);
        }
        if (!count) break;
        unsigned mark=0;
        for (size_t i=0;i<count;++i) {
            /* A byte belongs to the burst whose end mark comes at or after
             * it: that idle instant is the frame's arrival (one character
             * after its last byte), not this 5 ms poll. */
            while (mark<mark_count && marks[mark].offset<i+1u) ++mark;
            const bool stamped=mark<mark_count;
            const uint32_t at=stamped ? marks[mark].tick : now;
            const uint32_t at_cycles=stamped ? marks[mark].cycles : 0u;
            if (micolink_feed(&parser,bytes[i],at,&sample)) {
                updated=true; active=MTF02_MICOLINK;
                if(cal_protocol || nav_enabled) capture_frame((struct mtf02_flow_frame){
                    .range_ms=at,.flow_ms=at,.sequence=sample.samples,.protocol=1,
                    .sensor_ms=sample.sensor_time_ms,.sensor_sequence=sample.sequence,.have_sensor_clock=true,
                    .quality=sample.flow_quality,.range_mm=(int32_t)sample.distance_mm,
                    .x=sample.flow_x,.y=sample.flow_y,.range_ok=micolink_range_valid(&sample,now),
                    .flow_ok=micolink_flow_valid(&sample,now),.end_cycles=at_cycles});
            }
            if (mtf02_msp_feed(&msp,bytes[i],at)) {
                msp_updated=true; active=MTF02_MSP;
                const struct mtf02_msp_sample *r=&msp.sample;
                /* 0x1f02 is the flow message. A range-only frame must not
                 * enqueue the last flow vector again. */
                if((cal_protocol || nav_enabled) && msp_flow_sequence!=r->flow_samples) {
                    capture_frame((struct mtf02_flow_frame){.range_ms=r->range_ms,.flow_ms=r->flow_ms,
                        .sequence=r->flow_samples,.protocol=2,.quality=r->flow_quality,
                        .range_mm=r->distance_mm,.x=r->motion_x,.y=r->motion_y,
                        .range_ok=mtf02_msp_range_valid(r,now),.flow_ok=mtf02_msp_flow_valid(r,now),
                        .end_cycles=at_cycles});
                }
                msp_flow_sequence=r->flow_samples;
            }
        }
        consumed+=count;
    }
    const bool mico_corrupt=parser.stats.checksum_errors+parser.stats.length_errors+parser.stats.timeouts!=mico_errors;
    const bool msp_corrupt=msp.stats.crc_errors+msp.stats.length_errors+msp.stats.timeouts!=msp_errors;
    if ((cal_protocol==1u && mico_corrupt) || (cal_protocol>=2u && msp_corrupt)) cal_fault|=MTF_NAV_CRC;
    if ((active==MTF02_MICOLINK && mico_corrupt) || (active==MTF02_MSP && msp_corrupt))
        nav_discontinuity(MTF_NAV_CRC);
    uart=serial_get_stats(6);
    uart.rx_bytes+=g_mtf_dma.bytes;
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    nav_published=nav_write; /* publish the complete batch after CRC and timing checks */
    if(cal_protocol) publish_cal();
    if (updated) g_mtf02=sample;
    if (msp_updated) g_mtf02_msp=msp.sample;
    g_mtf02_diag.msp=msp.stats; g_mtf02_diag.active_protocol=active;
    g_mtf02_diag.protocol=parser.stats; g_mtf02_diag.uart=uart;
    ++g_mtf02_diag.poll_cycles;
    OS_EXIT_CRITICAL();
}
bool mtf02_read(struct micolink_sample *sample)
{
    if (!sample) return false;
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL(); *sample=g_mtf02; OS_EXIT_CRITICAL();
    return sample->samples!=0u;
}
bool mtf02_read_msp(struct mtf02_msp_sample *sample)
{
    if (!sample) return false;
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL(); *sample=g_mtf02_msp; OS_EXIT_CRITICAL();
    return sample->range_samples!=0u || sample->flow_samples!=0u;
}
struct mtf02_diagnostics mtf02_get_diagnostics(void)
{
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    struct mtf02_diagnostics result=g_mtf02_diag;
    OS_EXIT_CRITICAL(); return result;
}
