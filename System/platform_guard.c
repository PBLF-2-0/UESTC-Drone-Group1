/* Watchdog, fault record and reset cause (Include/platform_guard.h). */
#include "platform_guard.h"
#include "reg.h"
#if !defined(PLATFORM_GUARD_HOST_TEST)
#include "ucos_ii.h"
#include "motor_output.h"
#endif

enum {
    RECORD_MAGIC = 0x50475244u, /* "PGRD" */
    CSR_LPWR = 1u << 31, CSR_WWDG = 1u << 30, CSR_IWDG = 1u << 29, CSR_SFT = 1u << 28,
    CSR_POR = 1u << 27, CSR_PIN = 1u << 26, CSR_BOR = 1u << 25,
    HEALTHY_MS = 10000u          /* uptime after which the fault streak counts as broken */
};
#define IWDG_KR  MMIO32(0x40003000u)
#define IWDG_PR  MMIO32(0x40003004u)
#define IWDG_RLR MMIO32(0x40003008u)
#define IWDG_SR  MMIO32(0x4000300cu)
#define DBGMCU_APB1_FZ MMIO32(0xe0042008u)
#define FLASH_OPTCR MMIO32(0x40023c14u)
#define SCB_AIRCR MMIO32(0xe000ed0cu)
#define SCB_CFSR  MMIO32(0xe000ed28u)
#define SCB_HFSR  MMIO32(0xe000ed2cu)
#define SCB_MMFAR MMIO32(0xe000ed34u)
#define SCB_BFAR  MMIO32(0xe000ed38u)

enum platform_reset platform_classify(uint32_t csr, bool fault_recorded)
{
    if (csr & CSR_IWDG) return PLATFORM_RESET_WATCHDOG;
    if (csr & CSR_SFT) return fault_recorded ? PLATFORM_RESET_FAULT : PLATFORM_RESET_SOFTWARE;
    if (csr & CSR_POR) return PLATFORM_RESET_POWER;           /* POR also sets BORRSTF and PINRSTF */
    if (csr & CSR_BOR) return PLATFORM_RESET_BROWNOUT;        /* BOR alone: VDD dipped below the BOR level */
    if (csr & (CSR_WWDG | CSR_LPWR)) return PLATFORM_RESET_OTHER;
    return PLATFORM_RESET_PIN;
}

uint8_t platform_stale(const uint32_t checkin_ms[PLATFORM_TASKS], uint32_t now)
{
    uint8_t mask = 0;
    for (unsigned i = 0; i < PLATFORM_TASKS; ++i)
        if ((uint32_t)(now - checkin_ms[i]) > PLATFORM_CHECKIN_MS) mask |= (uint8_t)(1u << i);
    return mask;
}

uint8_t platform_stale_at_reset(const uint32_t checkin_ms[PLATFORM_TASKS])
{
    uint32_t latest = checkin_ms[0];
    for (unsigned i = 1; i < PLATFORM_TASKS; ++i)
        if ((int32_t)(checkin_ms[i] - latest) > 0) latest = checkin_ms[i];
    /* The tasks still alive kept checking in until the reset (feeding had
     * stopped at most CHECKIN_MS + 0.75 s before it). */
    uint8_t mask = 0;
    for (unsigned i = 0; i < PLATFORM_TASKS; ++i)
        if ((uint32_t)(latest - checkin_ms[i]) > PLATFORM_CHECKIN_MS / 2u) mask |= (uint8_t)(1u << i);
    return mask;
}

void platform_record_boot(struct platform_record *r, uint32_t csr)
{
    const bool valid = r->magic == RECORD_MAGIC && r->magic_inv == ~RECORD_MAGIC;
    if (!valid) {
        const struct platform_record fresh = {.magic = RECORD_MAGIC, .magic_inv = ~RECORD_MAGIC};
        *r = fresh;
    }
    /* fault_new: written by platform_fault since the last boot. */
    const bool fault = valid && r->fault_new;
    r->fault_new = 0;
    const enum platform_reset cause = platform_classify(csr, fault);
    if (cause == PLATFORM_RESET_WATCHDOG) {
        r->stale_mask = platform_stale_at_reset(r->checkin_ms);
        r->fault_code = 0x0d06u; r->pc = r->lr = r->xpsr = 0u;
        r->cfsr = r->hfsr = r->mmfar = r->bfar = 0u;
    }
    if (cause == PLATFORM_RESET_WATCHDOG || cause == PLATFORM_RESET_FAULT) {
        if (r->consecutive < 255u) ++r->consecutive;
    } else r->consecutive = 0;
    if (cause == PLATFORM_RESET_WATCHDOG || cause == PLATFORM_RESET_FAULT || cause == PLATFORM_RESET_BROWNOUT) {
        r->ack_pending = 1u;
        r->cause = (uint8_t)cause;
        if (cause == PLATFORM_RESET_BROWNOUT) {
            r->fault_code = 0u; r->pc = r->lr = r->xpsr = 0u; r->stale_mask = 0u;
        }
    } else if (!r->ack_pending) {
        /* Nothing to confirm: report this boot's cause, no fault. */
        r->cause = (uint8_t)cause;
        r->fault_code = 0u; r->pc = r->lr = r->xpsr = 0u; r->cfsr = r->hfsr = 0u;
        r->stale_mask = 0u; r->running = 0u;
    }
    /* An unconfirmed cause survives pin and software resets (pressing reset
     * does not bypass the confirmation); a power cycle clears RAM. */
    r->safe_mode = r->consecutive >= PLATFORM_SAFE_AFTER;
    for (unsigned i = 0; i < PLATFORM_TASKS; ++i) r->checkin_ms[i] = 0u;
}

#if !defined(PLATFORM_GUARD_HOST_TEST)
static struct platform_record record __attribute__((section(".noinit")));
volatile struct platform_status g_platform;
extern volatile INT32U OSTime;

static void publish(void)
{
    g_platform = (struct platform_status){.cause = record.cause, .ack_pending = record.ack_pending,
        .running = record.running, .stale_mask = record.stale_mask, .consecutive = record.consecutive,
        .safe_mode = record.safe_mode, .fault_code = record.fault_code, .pc = record.pc, .lr = record.lr,
        .cfsr = record.cfsr, .hfsr = record.hfsr, .bor_bits = (uint8_t)((FLASH_OPTCR >> 2) & 3u)};
}

static void iwdg_start(void)
{
    DBGMCU_APB1_FZ |= 1u << 12;   /* DBG_IWDG_STOP: no reset while halted in a debugger */
    IWDG_KR = 0xccccu;            /* start (turns the LSI on) */
    IWDG_KR = 0x5555u;            /* unlock PR and RLR */
    IWDG_PR = PLATFORM_IWDG_PRESCALER_BITS;
    IWDG_RLR = PLATFORM_IWDG_RELOAD;
    for (unsigned guard = 100000u; guard && (IWDG_SR & 3u); --guard) { } /* PVU, RVU: about 5 LSI cycles */
    IWDG_KR = 0xaaaau;
}

void platform_boot(uint32_t rcc_csr)
{
    platform_record_boot(&record, rcc_csr);
    for (unsigned i = 0; i < PLATFORM_TASKS; ++i) record.checkin_ms[i] = 0u; /* OSTime starts at 0 */
    publish();
    if (!record.safe_mode) iwdg_start();
}

void platform_checkin(enum platform_task task, uint32_t now)
{
    if ((unsigned)task < PLATFORM_TASKS) record.checkin_ms[task] = now;
}

void platform_service(uint32_t now, uint8_t running)
{
    record.uptime_ms = now;
    if (!record.ack_pending) record.running = running;
    if (record.consecutive && now >= HEALTHY_MS) record.consecutive = 0;
    if (!platform_stale(record.checkin_ms, now)) IWDG_KR = 0xaaaau;
}

bool platform_live_allowed(void) { return !record.ack_pending; }

uint8_t platform_acknowledge(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    record.ack_pending = 0u;
    g_platform.ack_pending = 0u;
    OS_EXIT_CRITICAL();
    return 0u;
}

void platform_fault(uint32_t code, const uint32_t *frame)
{
    record.fault_new = 1u;
    record.fault_code = code;
    record.pc = frame ? frame[6] : 0u;
    record.lr = frame ? frame[5] : 0u;
    record.xpsr = frame ? frame[7] : 0u;
    record.cfsr = SCB_CFSR; record.hfsr = SCB_HFSR; record.mmfar = SCB_MMFAR; record.bfar = SCB_BFAR;
    record.uptime_ms = OSTime;
    if (record.safe_mode) for (;;) { } /* a fault at every boot: stay halted, motors stopped */
    __asm volatile ("dsb" ::: "memory");
    SCB_AIRCR = 0x05fa0004u | (SCB_AIRCR & 0x700u); /* SYSRESETREQ, keep PRIGROUP */
    __asm volatile ("dsb" ::: "memory");
    for (;;) { }
}

/* Start/startup.c fault entries (stacked frame: r0 r1 r2 r3 r12 lr pc xpsr). */
void app_fault_entry(const uint32_t *frame, uint32_t exception)
{
    motor_output_stop();
    platform_fault(0xf000u | (exception & 0xffu), frame);
}
#endif
