#include "attitude_irq.h"
#include "reg.h"
#include "ucos_ii.h"

#if ENABLE_IMU_IRQ
#define EXTI_IMR MMIO32(0x40013c00u)
#define EXTI_RTSR MMIO32(0x40013c08u)
#define EXTI_FTSR MMIO32(0x40013c0cu)
#define EXTI_PR MMIO32(0x40013c14u)
#define SYSCFG_EXTICR1 MMIO32(0x40013808u)
#define SYSCFG_EXTICR2 MMIO32(0x4001380cu)

enum { IMU_PIN = 2u, MAG_PIN = 4u, EXTI2_IRQ = 8u, EXTI4_IRQ = 10u };
static volatile uint8_t pending;
static volatile uint32_t imu_cycles, imu_tick;
static volatile bool imu_stamped;
static void (*notify_task)(void);
#endif
volatile struct attitude_irq_stats g_attitude_irq;

void attitude_irq_init(void (*notify)(void))
{
#if ENABLE_IMU_IRQ
    notify_task = notify;
    MMIO32(0x40023830u) |= (1u << 1) | (1u << 3); /* GPIOB and GPIOD */
    (void)MMIO32(0x40023830u);
    MMIO32(0x40023844u) |= 1u << 14; /* SYSCFG */
    (void)MMIO32(0x40023844u);
    MMIO32(0x40020c00u) &= ~(3u << (2u * IMU_PIN));
    MMIO32(0x40020400u) &= ~(3u << (2u * MAG_PIN));
    SYSCFG_EXTICR1 = (SYSCFG_EXTICR1 & ~(15u << 8)) | (3u << 8); /* EXTI2 from PD2 */
    SYSCFG_EXTICR2 = (SYSCFG_EXTICR2 & ~15u) | 1u; /* EXTI4 from PB4 */
    /* IMU data ready at priority 5: above ADC DMA and UART DMA (6, 7) so
     * sample timestamping is not delayed by DMA handlers, while staying below
     * the uC/OS mask (BASEPRI 0x40 = level 4) because it posts a semaphore. */
    MMIO8(0xe000e400u + EXTI2_IRQ) = 5u << 4;
    MMIO8(0xe000e400u + EXTI4_IRQ) = 7u << 4;
    MMIO32(0xe000e280u) = (1u << EXTI2_IRQ) | (1u << EXTI4_IRQ);
    MMIO32(0xe000e100u) = (1u << EXTI2_IRQ) | (1u << EXTI4_IRQ);
#else
    (void)notify;
#endif
}

void attitude_irq_configure(unsigned device, bool enabled, bool rising)
{
#if ENABLE_IMU_IRQ
    const bool imu = device == ATTITUDE_IMU_EDGE;
    const unsigned pin = imu ? IMU_PIN : MAG_PIN;
    const uint32_t bit = 1u << pin;
    const unsigned shift = 2u * pin;
    const uintptr_t pulls = imu ? 0x40020c0cu : 0x4002040cu;
    EXTI_IMR &= ~bit;
    MMIO32(pulls) = (MMIO32(pulls) & ~(3u << shift)) | ((rising ? 2u : 1u) << shift);
    EXTI_RTSR = (EXTI_RTSR & ~bit) | (rising ? bit : 0u);
    EXTI_FTSR = (EXTI_FTSR & ~bit) | (rising ? 0u : bit);
    EXTI_PR = bit;
    if (enabled) EXTI_IMR |= bit;
#else
    (void)device; (void)enabled; (void)rising;
#endif
}

uint8_t attitude_irq_take(void)
{
#if ENABLE_IMU_IRQ
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const uint8_t edges = pending;
    pending = 0;
    OS_EXIT_CRITICAL();
    return edges;
#else
    return 0u;
#endif
}

#if ENABLE_IMU_IRQ
static void data_ready(uint32_t line, uint8_t event, volatile uint32_t *count)
{
    if (!(EXTI_PR & line)) return;
    EXTI_PR = line;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    OSIntEnter();
    const bool wake = pending == 0;
    pending |= event;
    ++*count;
    OS_EXIT_CRITICAL();
    if (wake) notify_task();
    OSIntExit();
}
#endif

bool attitude_irq_imu_stamp(uint32_t *cycles, uint32_t *tick)
{
#if ENABLE_IMU_IRQ
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const bool stamped = imu_stamped;
    *cycles = imu_cycles; *tick = imu_tick;
    OS_EXIT_CRITICAL();
    return stamped;
#else
    (void)cycles; (void)tick;
    return false;
#endif
}

#if ENABLE_IMU_IRQ
void EXTI2_IRQHandler(void)
{
    /* First thing: the instant of the edge (DWT CYCCNT, 84 per us). */
    const uint32_t cycles = MMIO32(0xe0001004u);
    if (EXTI_PR & (1u << IMU_PIN)) { imu_cycles = cycles; imu_tick = OSTime; imu_stamped = true; }
    data_ready(1u << IMU_PIN, ATTITUDE_IMU_EDGE, &g_attitude_irq.imu);
}
void EXTI4_IRQHandler(void) { data_ready(1u << MAG_PIN, ATTITUDE_MAG_EDGE, &g_attitude_irq.mag); }
#endif
