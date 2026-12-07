#ifndef PLATFORM_GUARD_H
#define PLATFORM_GUARD_H
/* Independent watchdog, fault record kept across a reset, reset cause and
 * fault acknowledgement.
 *
 * Watchdog: IWDG on the LSI (32 kHz nominal, 17..47 kHz in DS10086), /32,
 * reload 400 = 0.40 s nominal (0.27..0.75 s). It is fed by the control
 * (motor) task only while the sensor and receiver tasks have also checked in
 * within PLATFORM_CHECKIN_MS. A check-in means "the task's loop is still
 * turning", never "its data is valid": an IMU that does not answer, a range
 * finder gone bad, a 400 ms Flash erase or a record download are handled by
 * their own grace periods and degrade logic, which the watchdog must never
 * pre-empt (a reset in the air is a crash). The Flash, OLED and Bluetooth
 * tasks do not check in at all (a sector erase takes up to 400 ms).
 *
 * After a watchdog reset, a fault reset or a brown-out the board reports the
 * cause (station line H) and refuses a live start until the station confirms
 * it (command 'C'). There is no automatic restart in the air: the ESCs need
 * a zero-throttle stretch to arm again and the gyro bias a still craft
 * (ArduPilot likewise refuses to arm with an unread crash dump). Three such
 * resets in a row (a fault at boot) stop the watchdog and halt instead of
 * restarting forever. */
#include <stdbool.h>
#include <stdint.h>

enum {
    PLATFORM_IWDG_PRESCALER_BITS = 3u, /* /32 */
    PLATFORM_IWDG_RELOAD = 400u,       /* 400 / (32 kHz / 32) = 0.40 s */
    /* Longest gap between two check-ins of one task that still counts as
     * alive. The sensor task's longest single step is MPU6050_Init (100 ms
     * reset wait plus about ten 8 ms-bounded transfers), so 300 ms leaves a
     * factor of two; the receiver loop runs every 2 ms. */
    PLATFORM_CHECKIN_MS = 300u,
    PLATFORM_SAFE_AFTER = 3u            /* consecutive fault/watchdog resets */
};

enum platform_task { PLATFORM_TASK_SENSOR = 0, PLATFORM_TASK_CONTROL = 1, PLATFORM_TASK_RECEIVER = 2, PLATFORM_TASKS = 3 };

/* Cause of this boot, decided from RCC_CSR and the kept record. */
enum platform_reset {
    PLATFORM_RESET_POWER = 0,    /* power-on (POR) */
    PLATFORM_RESET_PIN = 1,      /* NRST pin / ST-Link reset */
    PLATFORM_RESET_WATCHDOG = 2, /* IWDG: a task stopped */
    PLATFORM_RESET_FAULT = 3,    /* HardFault, NMI or app_panic, recorded, then reset */
    PLATFORM_RESET_SOFTWARE = 4, /* software reset without a fault (debugger, flashing) */
    PLATFORM_RESET_BROWNOUT = 5, /* BOR without power-on: the supply dipped */
    PLATFORM_RESET_OTHER = 6     /* window watchdog, low-power */
};

/* Kept in .noinit across a reset (not across a power cycle). */
struct platform_record {
    uint32_t magic, magic_inv;
    uint32_t fault_code, pc, lr, xpsr, cfsr, hfsr, mmfar, bfar;
    uint32_t uptime_ms;           /* at the fault / last check-in */
    uint32_t checkin_ms[PLATFORM_TASKS];
    uint8_t running;              /* stage mode + 1 while a run was active, else 0 */
    uint8_t consecutive;          /* fault/watchdog resets in a row */
    uint8_t ack_pending;          /* the station has not confirmed the cause yet */
    uint8_t stale_mask;           /* watchdog: tasks whose loop had stopped (bit = enum platform_task) */
    uint8_t cause;                /* enum platform_reset: the one awaiting confirmation, else this boot's */
    uint8_t safe_mode;            /* watchdog off, panics halt */
    uint8_t fault_new;            /* platform_fault wrote this record since the last boot */
    uint8_t spare;
};

/* What the board reports (line H fields after the clock). */
struct platform_status {
    uint8_t cause, ack_pending, running, stale_mask, consecutive, safe_mode;
    /* FLASH_OPTCR BOR_LEV (bits 3..2), read at boot: 0 = level 3 (2.70 V,
     * needed at 84 MHz with 2 wait states), 1 = 2.40 V, 2 = 2.10 V,
     * 3 = off (factory). Reported, not modified by firmware. */
    uint8_t bor_bits;
    uint32_t fault_code, pc, lr, cfsr, hfsr;
};

/* Pure reset-classification and check-in helpers. */
enum platform_reset platform_classify(uint32_t rcc_csr, bool fault_recorded);
/* Boot: validates the kept record, classifies, updates it in place. */
void platform_record_boot(struct platform_record *r, uint32_t rcc_csr);
/* Tasks whose last check-in is older than PLATFORM_CHECKIN_MS at now. */
uint8_t platform_stale(const uint32_t checkin_ms[PLATFORM_TASKS], uint32_t now);
/* At boot after a watchdog reset: tasks that had stopped, relative to the
 * latest check-in recorded. */
uint8_t platform_stale_at_reset(const uint32_t checkin_ms[PLATFORM_TASKS]);

/* Firmware side (System/platform_guard.c). */
extern volatile struct platform_status g_platform;
void platform_boot(uint32_t rcc_csr);       /* before OSStart; starts the IWDG unless in safe mode */
void platform_checkin(enum platform_task task, uint32_t now);
/* Control task, every loop: feeds the IWDG when every task checked in. */
void platform_service(uint32_t now, uint8_t running);
bool platform_live_allowed(void);           /* no unconfirmed reset cause */
uint8_t platform_acknowledge(void);         /* station 'C': clears it; returns ack_pending after */
/* Fault entry (Start/startup.c, app_panic): motors are already stopped. */
void platform_fault(uint32_t code, const uint32_t *frame) __attribute__((noreturn));
#endif
