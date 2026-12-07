// usart1.c：PA9(TX)/PA10(RX)。USART1（HC-05）收发使用 DMA2；USART6 接收使用 DMA2 S1（mtf_uart_dma.c）。
#include "usart1.h"
#include "serial.h"
#include "ucos_ii.h"
#include "board_clock.h"
#include "reg.h"
enum { TX_SIZE=512, RX_SIZE=512 };
/* NF only reports that the majority vote saw noise on a bit; the byte itself is
 * valid. It is counted, not treated as a receive fault. */
enum { RX_PARITY=1u, RX_FRAMING=2u, RX_NOISE=4u, RX_OVERRUN=8u, RX_READY=32u,
       RX_FAULTS=RX_PARITY|RX_FRAMING|RX_OVERRUN };
struct serial_port {
    uintptr_t base;
    volatile uint16_t tx_head, tx_tail, rx_head, rx_tail;
    uint16_t rx_mask;
    volatile bool tx_busy;
    volatile struct serial_stats stats;
};
static struct serial_port ports[2];
/* USART1 RX uses rx1_ring (DMA2 S2) and USART6 is receive-only (MTF02P), so
 * only USART1 TX and USART6 RX keep software rings (saves 1024 B SRAM). */
static uint8_t tx1_buf[TX_SIZE];
static uint8_t rx6_buf[RX_SIZE];
volatile struct serial_rx_faults g_serial_rx_faults[2];
static bool control_only;
static volatile bool usart6_dma;
/* USART6 line idle in DMA mode: mtf_uart_dma.c stamps the end of each burst. */
__attribute__((weak)) void serial6_idle(void) { }
/* Preview and record frames queue only behind this many bytes, so a command
 * reply never waits long. 40 bytes is 42 ms at 9600; at 57600 and up a deeper
 * queue (up to six 36-byte record frames, 19 ms at 115200) keeps the link busy
 * between two Flash task passes: with 40 bytes a download ran at 234 rows/s,
 * well under the ~300 the link carries. */
static uint16_t preview_backlog = 40u;
static unsigned index_of(unsigned port) { return port==6u ? 1u : 0u; }

/* ---- USART1 (HC-05) on DMA2 ----
 * Receive: DMA2 Stream2 Channel4 (USART1_RX, RM0368 table 28), circular into
 * a 512-byte ring. The software head follows the DMA position on the line
 * idle interrupt (end of every burst), on half/complete transfer (at least
 * every 256 bytes) and whenever the task reads, so a lap cannot go unseen:
 * the old per-byte interrupt had to run within one character (87 us at
 * 115200), now the bound is 256 characters (22 ms). Transmit: DMA2 Stream7
 * Channel4 (USART1_TX) sends the queue's contiguous span from tail to head
 * (or to the ring end); the span stays out of the producers' free space until
 * its transfer-complete interrupt moves the tail, so nothing in flight is
 * overwritten, and the next span starts from there. Queueing order and the
 * preview backlog are those of the interrupt driver: a command reply waits
 * behind at most the same bytes as before.
 * DMA2 now carries S0 ADC1, S1 USART6_RX, S2 USART1_RX, S4 TIM1 (RGB), S7
 * USART1_TX: all APB2 peripherals against SRAM, no stream/channel shared.
 * ES0299 2.2.x ("DMA2 data corruption when managing AHB and APB2 peripherals
 * in a concurrent way") needs a DMA2 stream on an AHB peripheral (GPIO, CRC)
 * at the same time; none is used here, so it does not apply. */
#define DMA2_LISR  MMIO32(0x40026400u)
#define DMA2_HISR  MMIO32(0x40026404u)
#define DMA2_LIFCR MMIO32(0x40026408u)
#define DMA2_HIFCR MMIO32(0x4002640cu)
#define RX1_CR   MMIO32(0x40026440u)
#define RX1_NDTR MMIO32(0x40026444u)
#define RX1_PAR  MMIO32(0x40026448u)
#define RX1_M0AR MMIO32(0x4002644cu)
#define RX1_FCR  MMIO32(0x40026454u)
#define TX1_CR   MMIO32(0x400264b8u)
#define TX1_NDTR MMIO32(0x400264bcu)
#define TX1_PAR  MMIO32(0x400264c0u)
#define TX1_M0AR MMIO32(0x400264c4u)
#define TX1_FCR  MMIO32(0x400264ccu)
enum {
    RX1_RING = 512u, RX1_MASK = RX1_RING - 1u,
    /* Unread bytes beyond this count as an overflow (the DMA is about to
     * write over the oldest of them): all unread bytes are dropped and
     * counted, as the old ring did when full. */
    RX1_LIMIT = RX1_RING - 32u,
    RX1_TC = 1u << 21, RX1_HT = 1u << 20, RX1_ERR = (1u << 19) | (1u << 18), RX1_FLAGS = 0x003d0000u,
    TX1_TC = 1u << 27, TX1_ERR = (1u << 25) | (1u << 24), TX1_FLAGS = 0x0f400000u,
    DMA_EN = 1u, STOP_POLLS = 1000u, TX1_SPAN = 64u,
    USART1_DR = 0x40011004u, IRQ_DMA2_S2 = 58u, IRQ_DMA2_S7 = 70u
};
static uint8_t rx1_ring[RX1_RING] __attribute__((aligned(4)));
static uint32_t rx1_head, rx1_tail;   /* absolute byte counts */
static unsigned rx1_position;         /* last DMA write position */
static volatile bool tx1_active;
static uint16_t tx1_length;
volatile struct serial_dma_stats g_serial1_dma;

static void nvic_enable(unsigned irq)
{
    MMIO8(0xe000e400u+irq)=6u<<4; /* the same priority as the USART interrupts */
    MMIO32(0xe000e280u+(irq/32u)*4u)=1u<<(irq%32u);
    MMIO32(0xe000e100u+(irq/32u)*4u)=1u<<(irq%32u);
}
static void stream_stop(volatile uint32_t *cr)
{
    *cr &= ~DMA_EN;
    for (unsigned guard = STOP_POLLS * BOARD_POLL_SCALE; guard && (*cr & DMA_EN); --guard) { }
}
/* Caller holds the critical section (or is the interrupt). */
static void rx1_refresh(void)
{
    struct serial_port *p=&ports[0];
    const unsigned position=(RX1_RING-RX1_NDTR)&RX1_MASK;
    const unsigned added=(position-rx1_position)&RX1_MASK;
    rx1_position=position;
    rx1_head+=added; p->stats.rx_bytes+=added;
    if (rx1_head-rx1_tail>RX1_LIMIT) {
        p->stats.rx_dropped+=rx1_head-rx1_tail;
        rx1_tail=rx1_head;
    }
}
static void rx1_start(void)
{
    stream_stop(&RX1_CR);
    DMA2_LIFCR=RX1_FLAGS;
    RX1_PAR=USART1_DR;
    RX1_M0AR=(uint32_t)(uintptr_t)rx1_ring;
    RX1_NDTR=RX1_RING;
    RX1_FCR=0u; /* direct mode, byte to byte */
    /* Channel 4, high priority, memory increment, circular, peripheral to
     * memory; half, complete, transfer-error and direct-mode-error IRQs. */
    const uint32_t cr=(4u<<25)|(2u<<16)|(1u<<10)|(1u<<8)|(1u<<4)|(1u<<3)|(1u<<2)|(1u<<1);
    RX1_CR=cr;
    RX1_CR=cr|DMA_EN;
    /* The ring index is the absolute count mod RX1_RING: restart both at 0
     * together with the DMA position (unread bytes are dropped). */
    rx1_position=0; rx1_head=rx1_tail=0;
}
/* Caller holds the critical section: send the next contiguous span. */
static void tx1_start(void)
{
    struct serial_port *p=&ports[0];
    if (tx1_active || p->tx_tail==p->tx_head) return;
    const uint16_t tail=p->tx_tail, head=p->tx_head;
    /* At most TX1_SPAN bytes a span (5.6 ms at 115200): the tail moves on
     * often, so the preview backlog frees up as it did byte by byte and a
     * download keeps the link full; one interrupt per span. */
    const unsigned contiguous=head>tail ? (unsigned)head-tail : (unsigned)TX_SIZE-tail;
    tx1_length=(uint16_t)(contiguous<TX1_SPAN ? contiguous : TX1_SPAN);
    DMA2_HIFCR=TX1_FLAGS;
    TX1_PAR=USART1_DR;
    TX1_M0AR=(uint32_t)(uintptr_t)&tx1_buf[tail];
    TX1_NDTR=tx1_length;
    TX1_FCR=0u;
    /* Channel 4, medium priority, memory increment, memory to peripheral,
     * transfer-complete and error IRQs. */
    const uint32_t cr=(4u<<25)|(1u<<16)|(1u<<10)|(1u<<6)|(1u<<4)|(1u<<2)|(1u<<1);
    TX1_CR=cr;
    TX1_CR=cr|DMA_EN;
    tx1_active=true;
    ++g_serial1_dma.tx_spans;
}

void serial_init(unsigned port, uint32_t baud)
{
    if ((port!=1u && port!=6u) || baud<1200u || baud>115200u) return;
    if (port==1u) preview_backlog = baud>=57600u ? 180u : 40u;
    const unsigned index=index_of(port);
    struct serial_port *p=&ports[index];
    unsigned irq=port==1u ? 37u : 71u;
    MMIO32(0xe000e180u+(irq/32u)*4u)=1u<<(irq%32u);
    if (port==1u) {
        /* Stop both streams before resetting queue indices (RM0368 9.3.17:
         * EN reads 0 once the active transfer finishes) so a pending TC IRQ
         * cannot restart from the cleared queue. */
        MMIO32(0x40023830u) |= 1u<<22; /* DMA2 clock */
        (void)MMIO32(0x40023830u);
        stream_stop(&TX1_CR); stream_stop(&RX1_CR);
        DMA2_HIFCR=TX1_FLAGS; DMA2_LIFCR=RX1_FLAGS;
        tx1_active=false; rx1_head=rx1_tail=0; rx1_position=0;
    }
    p->base=port==1u ? 0x40011000u : 0x40011400u;
    p->tx_head=p->tx_tail=p->rx_head=p->rx_tail=0;
    p->rx_mask=port==6u ? RX_SIZE-1u : 127u;
    p->tx_busy=false;
    p->stats=(struct serial_stats){0};
    g_serial_rx_faults[index]=(struct serial_rx_faults){0};
    if (index==1u) usart6_dma=false;
    uintptr_t gpio=port==1u ? 0x40020000u : 0x40020800u;
    unsigned pin=port==1u ? 9u : 6u;
    unsigned af=port==1u ? 7u : 8u;
    MMIO32(0x40023830) |= port==1u ? 1u : 4u;
    MMIO32(0x40023844) |= port==1u ? 1u<<4 : 1u<<5;
    (void)MMIO32(0x40023844);
    for (unsigned n=pin; n<pin+2; ++n) {
        MMIO32(gpio)=(MMIO32(gpio)&~(3u<<(n*2))) | (2u<<(n*2));
        MMIO32(gpio+4)&=~(1u<<n);
        MMIO32(gpio+12)=(MMIO32(gpio+12)&~(3u<<(n*2))) | (1u<<(n*2));
        uintptr_t afr=gpio+0x20+(n/8u)*4u;
        MMIO32(afr)=(MMIO32(afr)&~(15u<<((n%8u)*4))) | (af<<((n%8u)*4));
    }
    MMIO32(p->base+12)=0;
    /* USART1 and USART6 are on APB2 (84 MHz): 115200 -> 729 (+0.02 %),
     * 38400 -> 2188 (-0.01 %), 9600 -> 8750 (0 %). At 16 MHz it was 139
     * (-0.08 %). The receiver tolerates about 3.75 % in all (RM0368 19.3.5). */
    MMIO32(p->base+8)=BOARD_USART_BRR(BOARD_PCLK2_HZ,baud);
    MMIO32(p->base+16)=0; MMIO32(p->base+20)=0; /* 8N1, no flow control */
    MMIO32(0xe000ed0c)=0x05fa0300u; /* PRIGROUP=3: all four bits preemptive */
    MMIO8(0xe000e400u+irq)=6u<<4;
    MMIO32(0xe000e280u+(irq/32u)*4u)=1u<<(irq%32u);
    MMIO32(0xe000e100u+(irq/32u)*4u)=1u<<(irq%32u);
    if (port==1u) {
        /* DMAR, DMAT and EIE (framing, noise, overrun raise the USART IRQ). */
        MMIO32(p->base+20)=(1u<<7)|(1u<<6)|1u;
        rx1_start();
        nvic_enable(IRQ_DMA2_S2); nvic_enable(IRQ_DMA2_S7);
        /* UE, IDLEIE, TE, RE: no per-byte RXNE or TXE interrupts. */
        MMIO32(p->base+12)=(1u<<13)|(1u<<4)|(1u<<3)|(1u<<2);
        return;
    }
    MMIO32(p->base+12)=(1u<<13)|(1u<<5)|(1u<<3)|(1u<<2);
}
static bool serial_queue(unsigned port, const char *data, size_t n, bool control, unsigned backlog)
{
    if (port!=1u || !data || n>=TX_SIZE) return false;
    struct serial_port *p=&ports[0];
    if (!p->base) return false;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    unsigned free=(p->tx_tail-p->tx_head-1u)&(TX_SIZE-1u);
    if ((control_only && !control) || p->tx_busy || n > free ||
        TX_SIZE - 1u - free > backlog) {
        ++p->stats.tx_dropped;
        OS_EXIT_CRITICAL();
        return false;
    }
    /* Claim a producer without masking RX while copying. ISR only consumes up
     * to the published head; competing producers return false, never wait.
     */
    p->tx_busy=true;
    uint16_t head=p->tx_head;
    OS_EXIT_CRITICAL();
    for (size_t i=0;i<n;++i) { tx1_buf[head]=(uint8_t)data[i]; head=(head+1u)&(TX_SIZE-1u); }
    OS_ENTER_CRITICAL();
    p->tx_head=head;
    p->tx_busy=false;
    tx1_start();
    OS_EXIT_CRITICAL();
    return true;
}
bool serial_write(unsigned port, const char *data, size_t length)
{
    return serial_queue(port, data, length, false, TX_SIZE - 1u);
}
bool serial_write_control(const char *data, size_t length)
{
    return serial_queue(1u, data, length, true, TX_SIZE - 1u);
}
bool serial_write_preview(const char *data, size_t length)
{
    return serial_queue(1u, data, length, false, preview_backlog);
}
void serial_control_only(bool enabled)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    control_only = enabled;
    OS_EXIT_CRITICAL();
}
bool serial_read(unsigned port, uint8_t *byte)
{
    if ((port!=1u && port!=6u) || !byte) return false;
    struct serial_port *p=&ports[index_of(port)];
    if (!p->base) return false;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    if (port==1u) {
        rx1_refresh();
        if (rx1_head==rx1_tail) { OS_EXIT_CRITICAL(); return false; }
        *byte=rx1_ring[rx1_tail&RX1_MASK]; ++rx1_tail;
        OS_EXIT_CRITICAL(); return true;
    }
    if (p->rx_head==p->rx_tail) { OS_EXIT_CRITICAL(); return false; }
    *byte=rx6_buf[p->rx_tail]; p->rx_tail=(p->rx_tail+1u)&p->rx_mask;
    OS_EXIT_CRITICAL(); return true;
}
void serial_discard_rx(unsigned port)
{
    if (port!=1u && port!=6u) return;
    struct serial_port *p=&ports[index_of(port)];
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    if (port==1u) { rx1_refresh(); rx1_tail=rx1_head; }
    else p->rx_tail=p->rx_head;
    OS_EXIT_CRITICAL();
}
struct serial_stats serial_get_stats(unsigned port)
{
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    struct serial_stats s=ports[index_of(port)].stats;
    OS_EXIT_CRITICAL(); return s;
}

void serial6_route_rx_dma(bool enabled)
{
    struct serial_port *p=&ports[1];
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    if (enabled) {
        MMIO32(p->base+12)&=~(1u<<5); /* Only the DMA may read DR on RXNE. */
        MMIO32(p->base+12)|=1u<<4;    /* IDLEIE: one interrupt at the end of each burst */
        usart6_dma=true;
        MMIO32(p->base+20)|=(1u<<6)|1u; /* DMAR and error IRQ. */
    } else {
        MMIO32(p->base+20)&=~((1u<<6)|1u);
        usart6_dma=false;
        MMIO32(p->base+12)&=~(1u<<4);
        MMIO32(p->base+12)|=1u<<5;
    }
    OS_EXIT_CRITICAL();
}

static void interrupt(unsigned index)
{
    struct serial_port *p=&ports[index];
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL(); OSIntEnter(); OS_EXIT_CRITICAL();
    uint32_t sr=MMIO32(p->base);
    if (index==0u) {
        /* USART1, DMA mode: only line idle and receive errors interrupt.
         * Both clear with SR then DR; the DMA has taken every byte by then
         * (a byte stays in DR for a whole character, the DMA request is
         * served within cycles). */
        if (sr&((1u<<4)|RX_FAULTS|RX_NOISE)) {
            (void)MMIO32(p->base+4);
            if (sr&RX_NOISE) ++g_serial_rx_faults[0].noise;
            if (sr&RX_FAULTS) {
                ++p->stats.errors;
                volatile struct serial_rx_faults *faults=&g_serial_rx_faults[0];
                if (sr&RX_PARITY) ++faults->parity;
                if (sr&RX_FRAMING) ++faults->framing;
                if (sr&RX_OVERRUN) ++faults->overrun;
            }
            if (sr&(1u<<4)) ++g_serial1_dma.idle;
            OS_ENTER_CRITICAL(); rx1_refresh(); OS_EXIT_CRITICAL();
        }
        OSIntExit();
        return;
    }
    const bool dma=index==1u && usart6_dma;
    if (dma && (sr&(1u<<4)) && !(sr&RX_FAULTS)) {
        /* IDLE: cleared by SR then DR. The line has been quiet a whole
         * character, so RXNE is clear and the DMA owns no byte here. */
        (void)MMIO32(p->base+4);
        serial6_idle();
    }
    if ((sr&RX_FAULTS) || (!dma && (sr&RX_READY))) {
        /* In DMA mode the task discards the entire uncertain span and rearms. */
        if (dma) MMIO32(p->base+20)&=~((1u<<6)|1u);
        uint8_t data=(uint8_t)MMIO32(p->base+4); /* SR then DR clears errors */
        if (sr&RX_NOISE) ++g_serial_rx_faults[index].noise;
        if (sr&RX_FAULTS) {
            ++p->stats.errors;
            volatile struct serial_rx_faults *faults=&g_serial_rx_faults[index];
            if (sr&RX_PARITY) ++faults->parity;
            if (sr&RX_FRAMING) ++faults->framing;
            if (sr&RX_OVERRUN) ++faults->overrun;
        } else {
            uint16_t next=(p->rx_head+1u)&p->rx_mask;
            if (next==p->rx_tail) ++p->stats.rx_dropped;
            else { rx6_buf[p->rx_head]=data; p->rx_head=next; ++p->stats.rx_bytes; }
        }
    }
    OSIntExit();
}
void USART1_IRQHandler(void) { interrupt(0); }
/* USART1 receive DMA: half and complete transfer keep the head current
 * during a long burst; an error stops the stream, so it is restarted and the
 * span counted as a receive error (the command reader resets on it). */
void DMA2_Stream2_IRQHandler(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL(); OSIntEnter(); OS_EXIT_CRITICAL();
    const uint32_t flags=DMA2_LISR&RX1_FLAGS;
    DMA2_LIFCR=flags;
    OS_ENTER_CRITICAL();
    if (flags&RX1_ERR) {
        ++ports[0].stats.errors; ++g_serial1_dma.rx_errors;
        rx1_refresh(); rx1_start();
    } else rx1_refresh();
    OS_EXIT_CRITICAL();
    OSIntExit();
}
/* USART1 transmit DMA: the span is sent (or lost on an error); move the tail
 * past it and start the next one. */
void DMA2_Stream7_IRQHandler(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL(); OSIntEnter(); OS_EXIT_CRITICAL();
    const uint32_t flags=DMA2_HISR&TX1_FLAGS;
    DMA2_HIFCR=flags;
    struct serial_port *p=&ports[0];
    OS_ENTER_CRITICAL();
    if (tx1_active && (flags&(TX1_TC|TX1_ERR))) {
        if (flags&TX1_ERR) { stream_stop(&TX1_CR); p->stats.tx_dropped+=tx1_length; ++g_serial1_dma.tx_errors; }
        else p->stats.tx_bytes+=tx1_length;
        p->tx_tail=(uint16_t)((p->tx_tail+tx1_length)&(TX_SIZE-1u));
        tx1_active=false;
        tx1_start();
    }
    OS_EXIT_CRITICAL();
    OSIntExit();
}
void USART6_IRQHandler(void) { interrupt(1); }
void USART1_Init(uint32_t baudrate) { serial_init(1,baudrate); }
void USART1_SendChar(uint8_t ch) { (void)serial_write(1,(const char *)&ch,1); }
void USART1_SendString(char *str)
{
    if (!str) return;
    size_t length=0; while (str[length]) ++length;
    /* Compatibility interface; one low-priority task owns UART output. */
    while (length) {
        size_t n=length>200u ? 200u : length;
        uint32_t begin=OSTimeGet();
        while (!serial_write(1,str,n)) {
            if (!OSRunning || OSIntNesting || (uint32_t)(OSTimeGet()-begin)>500u) return;
            OSTimeDly(1);
        }
        str+=n; length-=n;
    }
}
void USART1_SendNumber(int32_t num)
{
    char buffer[12]; unsigned n=11; buffer[n]=0;
    uint32_t magnitude=num<0 ? 0u-(uint32_t)num : (uint32_t)num;
    do { buffer[--n]=(char)('0'+magnitude%10u); magnitude/=10u; } while(magnitude);
    if (num<0) buffer[--n]='-';
    USART1_SendString(&buffer[n]);
}
