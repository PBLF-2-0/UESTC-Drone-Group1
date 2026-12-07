/* STM32F401 RM0368 section 18.3.3: hardware I2C1, PB8/PB9 AF4.
 * Transactions use I2C1. A bounded open-drain bus clear handles a target
 * holding SDA low after the controller releases both pins. Polls remain preemptible;
 * only ADDR/STOP/final DR ordering uses short uC/OS-II critical sections.
 * ES0299 2.9.4: standard mode stays at 80kHz, outside the 88..100kHz limitation;
 * the v2.7 default is 400kHz fast mode (see hw_i2c.h).
 */
#include "hw_i2c.h"
#include "i2c1_io.h"
#include "microtime.h"
#include "board_clock.h"
#include "ucos_ii.h"
#define RCC_AHB1ENR 0x40023830u
#define RCC_APB1ENR 0x40023840u
#define GPIO_MODER  0x40020400u
#define GPIO_OTYPER 0x40020404u
#define GPIO_SPEED  0x40020408u
#define GPIO_PUPDR  0x4002040cu
#define GPIO_IDR    0x40020410u
#define GPIO_BSRR   0x40020418u
#define GPIO_AFRH   0x40020424u
#define CR1         0x40005400u
#define CR2         0x40005404u
#define OAR1        0x40005408u
#define OAR2        0x4000540cu
#define DR          0x40005410u
#define SR1         0x40005414u
#define SR2         0x40005418u
#define CCR         0x4000541cu
#define TRISE       0x40005420u
#define FLTR        0x40005424u
#define PE          (1u<<0)
#define START       (1u<<8)
#define STOP        (1u<<9)
#define ACK         (1u<<10)
#define POS         (1u<<11)
#define SWRST       (1u<<15)
#define SB          (1u<<0)
#define ADDR        (1u<<1)
#define BTF         (1u<<2)
#define RXNE        (1u<<6)
#define TXE         (1u<<7)
#define BERR        (1u<<8)
#define ARLO        (1u<<9)
#define AF          (1u<<10)
#define OVR         (1u<<11)
#define HW_TIMEOUT  (1u<<14)
#define ERROR_FLAGS (BERR|ARLO|AF|OVR|HW_TIMEOUT)
#define MSL         1u
#define BUSY        2u
#define SCL         (1u<<8)
#define SDA         (1u<<9)
#define LINES       (SCL|SDA)
#define PIN_MASK    (15u<<16)
/* I2C1 is on APB1 (42 MHz, board.h). Fail compilation on clock drift. */
STATIC_ASSERT(BOARD_PCLK1_HZ==42000000u, i2c1_requires_apb1_42mhz);
volatile struct i2c_diagnostics g_i2c;
static bool owned;
struct deadline { uint32_t start, cycles, polls; };
static struct deadline deadline_us(uint32_t us)
{
    struct deadline d={microtime_cycles(), us*(BOARD_CPU_HZ/1000000u), 200000u};
    return d;
}
static bool expired(struct deadline *d)
{
    if (!d->polls) return true;
    --d->polls;
    return (uint32_t)(microtime_cycles()-d->start)>=d->cycles;
}
static void modify(uintptr_t address, uint32_t clear, uint32_t set)
{
    i2c1_write(address,(i2c1_read(address)&~clear)|set);
}
static bool acquire(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    bool available=!owned;
    if (available) owned=true; else ++g_i2c.busy_rejections;
    OS_EXIT_CRITICAL();
    return available;
}
static void release(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL(); owned=false; OS_EXIT_CRITICAL();
}
static void peripheral_reset(void)
{
    i2c1_write(CR1,SWRST); i2c1_write(CR1,0);
    i2c1_write(CR2,BOARD_I2C_FREQ_MHZ); /* FREQ = PCLK1 in MHz, no IRQ/DMA requests */
    i2c1_write(OAR1,1u<<14); i2c1_write(OAR2,0);
#if HW_I2C_HZ > 100000u
    /* RM0368 18.6.8/18.6.9 fast mode, DUTY=0: Thigh=CCR*Tpclk, Tlow=2*CCR*Tpclk.
     * 42 MHz / (3*400 kHz) = 35 -> exactly 400 kHz (16 MHz: CCR 13, 410 kHz,
     * +2.6 %). Rise time limit 300 ns -> TRISE 13 (was 5). */
    i2c1_write(CCR,(1u<<15)|BOARD_I2C_FAST_CCR(HW_I2C_HZ));
    i2c1_write(TRISE,BOARD_I2C_FAST_TRISE);
#else
    i2c1_write(CCR,BOARD_I2C_STD_CCR(HW_I2C_HZ)); /* standard mode: CCR=262 at 80 kHz */
    i2c1_write(TRISE,BOARD_I2C_STD_TRISE);
#endif
    i2c1_write(FLTR,0); /* analogue filter on, no digital delay */
    i2c1_write(CR1,PE|ACK);
}
void hw_i2c_init(void)
{
    modify(RCC_AHB1ENR,0,1u<<1); (void)i2c1_read(RCC_AHB1ENR);
    modify(RCC_APB1ENR,0,1u<<21); (void)i2c1_read(RCC_APB1ENR);
    i2c1_write(CR1,0);
    modify(GPIO_OTYPER,0,LINES);
    modify(GPIO_SPEED,PIN_MASK,5u<<16); /* 25MHz GPIO speed */
    modify(GPIO_PUPDR,PIN_MASK,5u<<16); /* weak backup; external pull-ups required */
    modify(GPIO_AFRH,0xffu,0x44u);
    modify(GPIO_MODER,PIN_MASK,10u<<16); /* Keep PB8/PB9 in AF4. */
    peripheral_reset();
}
static enum bus_result wait_idle(struct deadline *d)
{
    while ((i2c1_read(CR1)&STOP) || (i2c1_read(SR2)&BUSY))
        if (expired(d)) return BUS_TIMEOUT;
    return expired(d) ? BUS_TIMEOUT : BUS_OK;
}
static bool clear_delay(struct deadline *d)
{
    const uint32_t start = microtime_cycles();
    const uint32_t cycles = 6u * (BOARD_CPU_HZ / 1000000u);
    for (unsigned guard = 512u * BOARD_POLL_SCALE; guard; --guard) { /* 6 us at any clock */
        if (expired(d)) return false;
        if ((uint32_t)(microtime_cycles() - start) >= cycles) return true;
    }
    return false;
}
static bool wait_released(uint32_t lines, struct deadline *d)
{
    while ((i2c1_read(GPIO_IDR) & lines) != lines)
        if (expired(d)) return false;
    return !expired(d);
}
static bool clear_bus(struct deadline *d)
{
    bool cleared = false;
    ++g_i2c.bus_clear_attempts;
    i2c1_write(GPIO_BSRR, LINES); /* Set open-drain latches to released before takeover. */
    modify(GPIO_MODER, PIN_MASK, 5u << 16);

    /* UM10204 3.1.16: clock a target out of an interrupted byte. */
    for (unsigned n = 0; n < 9u && !(i2c1_read(GPIO_IDR) & SDA); ++n) {
        i2c1_write(GPIO_BSRR, SCL << 16);
        if (!clear_delay(d)) goto restore;
        i2c1_write(GPIO_BSRR, SCL);
        if (!wait_released(SCL, d) || !clear_delay(d)) goto restore;
    }
    if ((i2c1_read(GPIO_IDR) & LINES) == LINES) {
        /* Complete with STOP. Pull SCL low first so pulling SDA low does not send START. */
        i2c1_write(GPIO_BSRR, SCL << 16);
        i2c1_write(GPIO_BSRR, SDA << 16);
        if (!clear_delay(d)) goto restore;
        i2c1_write(GPIO_BSRR, SCL);
        if (!wait_released(SCL, d) || !clear_delay(d)) goto restore;
        i2c1_write(GPIO_BSRR, SDA);
        cleared = wait_released(LINES, d) && clear_delay(d);
    }
restore:
    i2c1_write(GPIO_BSRR, LINES);
    modify(GPIO_MODER, PIN_MASK, 10u << 16);
    if (cleared) ++g_i2c.bus_clears;
    return cleared;
}
static enum bus_result recover(struct deadline *d)
{
    ++g_i2c.recoveries;
    d->polls = 2048u; /* Also bound recovery if the cycle counter stops. */
    i2c1_write(CR1, 0); /* Release controller outputs before assessing the target. */
    const bool settled = clear_delay(d);
    const uint32_t lines = i2c1_read(GPIO_IDR) & LINES;
    g_i2c.recovery_lines = lines;
    enum bus_result result = BUS_OK;
    if (!settled || !(lines & SCL)) result = BUS_TIMEOUT;
    else if (!(lines & SDA) && !clear_bus(d)) {
        result = (i2c1_read(GPIO_IDR) & SCL) && !expired(d) ? BUS_STUCK : BUS_TIMEOUT;
    }
    peripheral_reset();
    return result == BUS_OK ? wait_idle(d) : result;
}
static void account(enum bus_result e)
{
    g_i2c.last_result=(uint32_t)e;
    if (e==BUS_NACK) ++g_i2c.nacks;
    else if (e==BUS_TIMEOUT) ++g_i2c.timeouts;
    else if (e==BUS_STUCK) ++g_i2c.stuck;
    else if (e==BUS_ERROR) ++g_i2c.bus_errors;
}
enum bus_result hw_i2c_recover(void)
{
    if (!acquire()) return BUS_BUSY;
    struct deadline d=deadline_us(1000u);
    enum bus_result e=recover(&d);
    account(e); release(); return e;
}
/* Check errors before success flags. ES0299 2.9.1: BERR may be spurious in
 * controller mode; clear it and continue. A real stuck transfer still times out.
 */
static enum bus_result status(uint32_t flags, bool *ready)
{
    uint32_t s=i2c1_read(SR1);
    if (s&ERROR_FLAGS) {
        g_i2c.last_sr1=s;
        if (s&BERR) { i2c1_write(SR1,~BERR&0xffffu); ++g_i2c.spurious_berr; }
        if (s&ARLO) return BUS_ERROR;
        if (s&AF) return BUS_NACK;
        if (s&OVR) return BUS_ERROR;
        if (s&HW_TIMEOUT) return BUS_TIMEOUT;
    }
    *ready=(s&flags)==flags;
    return BUS_OK;
}
static enum bus_result wait_event(uint32_t flags, struct deadline *d)
{
    for (;;) {
        bool ready=false;
        enum bus_result e=status(flags,&ready);
        if (e!=BUS_OK) return e;
        /* Ready wins over the deadline: preemption may outlast it while the
         * hardware has already finished the event. */
        if (ready) return BUS_OK;
        if (expired(d)) return BUS_TIMEOUT;
    }
}
static void clear_addr(void) { (void)i2c1_read(SR1); (void)i2c1_read(SR2); }
static enum bus_result address_phase(uint8_t wire_address, struct deadline *d)
{
    modify(CR1,0,START);
    enum bus_result e=wait_event(SB,d);
    if (e!=BUS_OK) return e;
    i2c1_write(DR,wire_address);
    return wait_event(ADDR,d); /* caller clears ADDR after configuring ACK/POS */
}
static enum bus_result receive(uint8_t *data, size_t n, struct deadline *d)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    modify(CR1,ACK|POS,(n==2u ? POS : n>2u ? ACK : 0u));
    clear_addr();
    if (n==1u) modify(CR1,0,STOP);
    OS_EXIT_CRITICAL();
    if (n==1u) {
        enum bus_result e=wait_event(RXNE,d);
        if (e==BUS_OK) *data=(uint8_t)i2c1_read(DR);
        return e;
    }
    while (n>3u) {
        enum bus_result e=wait_event(RXNE,d);
        if (e!=BUS_OK) return e;
        *data++=(uint8_t)i2c1_read(DR); --n;
    }
    enum bus_result e=wait_event(BTF,d);
    if (e!=BUS_OK) return e;
    if (n==3u) {
        /* BTF holds SCL low: N-2 is in DR, N-1 in the shift register. */
        OS_ENTER_CRITICAL();
        modify(CR1,ACK,0); *data++=(uint8_t)i2c1_read(DR);
        OS_EXIT_CRITICAL();
        e=wait_event(BTF,d);
        if (e!=BUS_OK) return e;
    }
    OS_ENTER_CRITICAL();
    modify(CR1,0,STOP);
    *data++=(uint8_t)i2c1_read(DR); *data=(uint8_t)i2c1_read(DR);
    OS_EXIT_CRITICAL();
    return BUS_OK;
}
/* Error cleanup gets its own <=1ms polling deadline. No implicit retry of
 * sensor writes. Snapshot SR1 before SR2 (the latter may clear ADDR).
 */
static void abort_transfer(void)
{
    uint32_t s=i2c1_read(SR1), state=i2c1_read(SR2);
    g_i2c.last_sr1=s; g_i2c.last_sr2=state;
    struct deadline d=deadline_us(1000u);
    if (!(s&ARLO)) {
        if (state&MSL) modify(CR1,0,STOP);
        i2c1_write(SR1,~ERROR_FLAGS&0xffffu);
        if (wait_idle(&d)!=BUS_OK || (i2c1_read(GPIO_IDR)&LINES)!=LINES) {
            /* Retry the controller reset within a fresh bounded window. */
            d=deadline_us(1000u); (void)recover(&d); return;
        }
    }
    peripheral_reset(); /* also clears any incomplete START/ADDR/POS */
}
enum bus_result hw_i2c_transfer(uint8_t address, const uint8_t *tx, size_t nt,
                              uint8_t *rx, size_t nr)
{
    if (address>0x7fu || (!nt && !nr) || (nt && !tx) || (nr && !rx) ||
        nt>HW_I2C_MAX_BYTES || nr>HW_I2C_MAX_BYTES) return BUS_ARGUMENT;
    if (!acquire()) return BUS_BUSY;
    uint8_t received[HW_I2C_MAX_BYTES];
    ++g_i2c.transfers;
    g_i2c.last_sr1=0; g_i2c.last_sr2=0;
    struct deadline d=deadline_us(HW_I2C_TIMEOUT_US);
    enum bus_result e=BUS_OK;
    if ((i2c1_read(SR2)&BUSY) || (i2c1_read(GPIO_IDR)&LINES)!=LINES) {
        struct deadline recovery=deadline_us(1000u);
        e=recover(&recovery);
        if (e!=BUS_OK) {
            account(e); release(); return e;
        }
    }
    if (e==BUS_OK) e=wait_idle(&d);
    modify(CR1,POS|ACK,ACK);
    if (e==BUS_OK) e=address_phase((uint8_t)(address<<1 | (nt ? 0u : 1u)),&d);
    if (e==BUS_OK && nt) {
        clear_addr();
        for (size_t i=0;i<nt && e==BUS_OK;++i) {
            e=wait_event(TXE,&d);
            if (e==BUS_OK) i2c1_write(DR,tx[i]);
        }
        if (e==BUS_OK) e=wait_event(BTF,&d); /* ACK of final data byte */
        if (e==BUS_OK && nr) e=address_phase((uint8_t)(address<<1 | 1u),&d);
        else if (e==BUS_OK) modify(CR1,0,STOP);
    }
    if (e==BUS_OK && nr) e=receive(received,nr,&d);
    if (e==BUS_OK) e=wait_idle(&d);
    if (e!=BUS_OK) abort_transfer();
    else {
        modify(CR1,POS|ACK,ACK);
        for (size_t i=0;i<nr;++i) rx[i]=received[i];
    }
    account(e); release(); return e;
}
