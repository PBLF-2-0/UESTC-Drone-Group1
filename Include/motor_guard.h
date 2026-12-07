#ifndef MOTOR_GUARD_H
#define MOTOR_GUARD_H
#include "remote_bench.h"
#include "esc_power.h"

enum { MOTOR_POWER_START_AGE_MS=60u, MOTOR_POWER_RUN_AGE_MS=250u,
       MOTOR_POWER_MIN_MV=8000u };
/* This source is the board ADC task, not a UART ESC telemetry stream. A new
 * invalid or low-voltage measurement is rejected immediately. Only a late
 * measurement gets the runtime grace window. */
static inline enum remote_stop_reason motor_power_reason(uint32_t age_ms,uint32_t samples,
    uint32_t flags,uint32_t vin_mv,bool running)
{
    if (!samples || age_ms>(running?MOTOR_POWER_RUN_AGE_MS:MOTOR_POWER_START_AGE_MS))
        return REMOTE_POWER_STALE;
    if (!(flags&ESC_VIN_VALID)) return REMOTE_POWER_INVALID;
    if (vin_mv<MOTOR_POWER_MIN_MV) return REMOTE_UNDERVOLTAGE;
    return REMOTE_SAFE;
}

/* Motors that are already turning ride through a short power-measurement
 * glitch: an invalid ADC frame for up to 100 ms, low input for up to 250 ms (a
 * late frame already has its own 250 ms window). A start always needs a clean,
 * fresh sample; one guard state serves every powered path. */
enum { MOTOR_POWER_INVALID_GRACE_MS=100u, MOTOR_POWER_LOW_GRACE_MS=250u };
struct supply_guard { uint32_t bad_since; bool bad; };
static inline enum remote_stop_reason supply_guard_reason(struct supply_guard *guard,uint32_t now,
    uint32_t age_ms,uint32_t samples,uint32_t flags,uint32_t vin_mv,bool running)
{
    const enum remote_stop_reason raw=motor_power_reason(age_ms,samples,flags,vin_mv,running);
    if (raw==REMOTE_SAFE || !running) { guard->bad=false; return raw; }
    if (raw==REMOTE_POWER_STALE) return raw;
    if (!guard->bad) { guard->bad=true; guard->bad_since=now; }
    return now-guard->bad_since<(raw==REMOTE_UNDERVOLTAGE?MOTOR_POWER_LOW_GRACE_MS:MOTOR_POWER_INVALID_GRACE_MS) ?
        REMOTE_SAFE : raw;
}
#endif
