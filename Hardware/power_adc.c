#include "power_adc.h"
#include "esc_power_cfg.h"
#include "board_clock.h"
#include "reg.h"
#include "microtime.h"
#include "ucos_ii.h"

#define ADC_SR MMIO32(0x40012000u)
#define ADC_CR1 MMIO32(0x40012004u)
#define ADC_CR2 MMIO32(0x40012008u)
#define ADC_SMPR1 MMIO32(0x4001200cu)
#define ADC_SQR1 MMIO32(0x4001202cu)
#define ADC_SQR2 MMIO32(0x40012030u)
#define ADC_SQR3 MMIO32(0x40012034u)
#define ADC_CCR MMIO32(0x40012304u)
#define DMA_STATUS MMIO32(0x40026400u)
#define DMA_CLEAR MMIO32(0x40026408u)
#define DMA_CR MMIO32(0x40026410u)
#define DMA_NDTR MMIO32(0x40026414u)
#define DMA_PAR MMIO32(0x40026418u)
#define DMA_M0AR MMIO32(0x4002641cu)
#define DMA_FCR MMIO32(0x40026424u)
enum { DMA_ERROR=13u, DMA_HALF=16u, DMA_COMPLETE=32u, DMA_FLAGS=61u,
       ADC_OVERRUN=32u, ADC_OVERRUN_IRQ=1u<<26, HALF_VALUES=POWER_ADC_DMA_VALUES/2u };
/* ADC clock PCLK2/8 = 10.5 MHz (16 MHz build: 2 MHz; limit 36 MHz). A scan
 * of 4 inputs at 480+12 cycles takes 187.4 us; 42 scans per half buffer keep
 * the 7.872 ms publication period of the 16 MHz build (8 scans of 984 us),
 * and average 42 instead of 8 scans. */
STATIC_ASSERT(BOARD_ADC_HZ==10500000u && POWER_ADC_HALF_SCANS==42u,power_adc_clock_requires_apb2_84mhz);

volatile struct power_adc_diagnostics g_power_adc;
volatile uint16_t g_power_adc_dma[POWER_ADC_DMA_VALUES] __attribute__((aligned(4)));
static struct power_adc_snapshot latest;
static void (*publish)(const struct esc_power_sample *,uint32_t);
static uint32_t last_retry;

void power_adc_set_notify(void (*notify)(const struct esc_power_sample *,uint32_t)) { publish=notify; }

void power_adc_snapshot(struct power_adc_snapshot *sample)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL(); *sample=latest; OS_EXIT_CRITICAL();
}

static void publish_sample(struct esc_power_sample sample,uint16_t light)
{
    const uint32_t tick=OSTimeGet();
    latest.power=sample;latest.light=light;latest.tick=tick;++latest.sequence;
    g_power_adc.last_tick=tick;
    if (publish) publish(&sample,tick);
}

static void fail(uint32_t flags)
{
    ADC_CR1 &= ~ADC_OVERRUN_IRQ;
    ADC_CR2=0;
    DMA_CR &= ~1u;
    DMA_CLEAR=DMA_FLAGS; /* Only Stream0 flags; preserve USART6 Stream1. */
    ADC_SR=0;
    g_power_adc.running=false;
    g_power_adc.last_flags=flags;
    ++g_power_adc.errors;
    last_retry=OSTimeGet();
    struct esc_power_sample invalid=latest.power;
    invalid.flags=0;
    publish_sample(invalid,latest.light);
}

static bool start(void)
{
    ADC_CR2=0;
    DMA_CR &= ~1u;
    /* A stream still disabling is retried from the task. Never spin here. */
    if (DMA_CR&1u) return false;
    ADC_CR1=1u<<8; /* Scan the complete regular sequence. */
    ADC_CCR=(ADC_CCR&~(3u<<16))|(3u<<16)|(1u<<23); /* APB2/8 = 10.5 MHz, VREFINT. */
    ADC_SMPR1=(7u<<3)|(7u<<12)|(7u<<15)|(7u<<21); /* 480 cycles per input. */
    ADC_SQR1=3u<<20;
    ADC_SQR2=0;
    ADC_SQR3=11u|(14u<<5)|(15u<<10)|(17u<<15); /* Light, VIN, current, VREFINT. */
    ADC_SR=0;
    DMA_CLEAR=DMA_FLAGS;
    DMA_PAR=0x4001204cu;
    DMA_M0AR=(uint32_t)(uintptr_t)g_power_adc_dma;
    DMA_NDTR=POWER_ADC_DMA_VALUES;
    DMA_FCR=0; /* Direct mode, aligned halfwords, independent half-buffer ownership. */
    DMA_CR=(1u<<16)|(1u<<13)|(1u<<11)|(1u<<10)|(1u<<8)| /* Channel0, medium priority, circular. */
        (1u<<4)|(1u<<3)|(1u<<2)|(1u<<1)|1u; /* HT, TC, TE and DME interrupts. */
    ADC_CR1 |= ADC_OVERRUN_IRQ;
    /* 4 * (480+12) cycles / 10.5 MHz = 187.4 us per scan, 7.872 ms per half.
     * DMA receives each conversion; HT/TC publishes 42 coherent scans. */
    g_power_adc.running=true;
    ADC_CR2=(1u<<10)|(1u<<9)|(1u<<8)|(1u<<1)|1u;
    if (!microtime_delay_us(5u)) {fail(0x80000000u);return false;}
    ADC_CR2|=1u<<30;
    return true;
}

void power_adc_init(void)
{
    MMIO32(0x40023830u)|=(1u<<22)|(1u<<2);
    MMIO32(0x40023844u)|=1u<<8;
    (void)MMIO32(0x40023844u);
    const uint32_t pins=(3u<<2)|(3u<<8)|(3u<<10);
    MMIO32(0x4002080cu)&=~pins;
    MMIO32(0x40020800u)|=pins;
    MMIO8(0xe000e400u+56u)=7u<<4; /* DMA2 Stream0, below hard faults. */
    MMIO8(0xe000e400u+18u)=7u<<4; /* ADC overrun. */
    MMIO32(0xe000e284u)=1u<<24;
    MMIO32(0xe000e280u)=1u<<18;
    MMIO32(0xe000e104u)=1u<<24;
    MMIO32(0xe000e100u)=1u<<18;
    last_retry=OSTimeGet();
    (void)start();
}

void power_adc_service(void)
{
    if (g_power_adc.running || OSTimeGet()-last_retry<20u) return;
    last_retry=OSTimeGet();
    ++g_power_adc.restarts;
    (void)start();
}

static void completed_half(uint32_t flags)
{
    const bool first=(flags&DMA_HALF)!=0;
    unsigned remaining=DMA_NDTR;
    if (!remaining || remaining>POWER_ADC_DMA_VALUES ||
        (first?remaining>HALF_VALUES:remaining<=HALF_VALUES)) {
        ++g_power_adc.overruns;fail(flags);return;
    }
    uint32_t sum[POWER_ADC_CHANNELS]={0};
    const unsigned offset=first?0u:HALF_VALUES;
    for (unsigned scan=0;scan<POWER_ADC_HALF_SCANS;++scan)
        for (unsigned channel=0;channel<POWER_ADC_CHANNELS;++channel)
            sum[channel]+=g_power_adc_dma[offset+scan*POWER_ADC_CHANNELS+channel]&4095u;
    __sync_synchronize();
    remaining=DMA_NDTR;
    if (!remaining || (first?remaining>HALF_VALUES:remaining<=HALF_VALUES) || (ADC_SR&ADC_OVERRUN)) {
        ++g_power_adc.overruns;fail(flags);return;
    }
    uint16_t raw[POWER_ADC_CHANNELS];
    for (unsigned channel=0;channel<POWER_ADC_CHANNELS;++channel)
        raw[channel]=(uint16_t)((sum[channel]+POWER_ADC_HALF_SCANS/2u)/POWER_ADC_HALF_SCANS);
    struct esc_power_sample sample=esc_power_convert(raw[1],raw[2],raw[3],
        (uint16_t)(MMIO32(0x1fff7a28u)>>16),ESC_CUR_ZERO_MV,ESC_CUR_UV_PER_AMP);
    ++g_power_adc.frames;
    publish_sample(sample,raw[0]);
}

void DMA2_Stream0_IRQHandler(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();OSIntEnter();OS_EXIT_CRITICAL();
    const uint32_t began=microtime_cycles();
    const uint32_t flags=DMA_STATUS&DMA_FLAGS;
    DMA_CLEAR=flags;
    ++g_power_adc.irqs;
    if ((flags&DMA_ERROR) || (ADC_SR&ADC_OVERRUN) || (flags&(DMA_HALF|DMA_COMPLETE))==(DMA_HALF|DMA_COMPLETE)) {
        if (ADC_SR&ADC_OVERRUN || (flags&(DMA_HALF|DMA_COMPLETE))==(DMA_HALF|DMA_COMPLETE))++g_power_adc.overruns;
        fail(flags);
    } else if (g_power_adc.running && (flags&(DMA_HALF|DMA_COMPLETE))) completed_half(flags);
    const uint32_t elapsed=microtime_cycles()-began;
    if (elapsed>g_power_adc.max_irq_cycles) g_power_adc.max_irq_cycles=elapsed;
    OSIntExit();
}

void ADC_IRQHandler(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();OSIntEnter();OS_EXIT_CRITICAL();
    if (ADC_SR&ADC_OVERRUN) {++g_power_adc.overruns;fail(ADC_OVERRUN);}
    OSIntExit();
}
