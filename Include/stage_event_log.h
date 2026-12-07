#ifndef STAGE_EVENT_LOG_H
#define STAGE_EVENT_LOG_H

#include "flash_log.h"
#include <stdbool.h>

enum { STAGE_EVENT_CAPACITY=16, STAGE_LOG_TAKEOVER=16 };
struct stage_log_state { uint8_t mode, reason, flags; };
struct stage_log_event {
    uint32_t ms, number;
    uint16_t height_mm, collective, vin_mv;
    uint8_t from, to, reason, flags, motors, receiver;
};
struct stage_event_queue {
    struct stage_log_event item[STAGE_EVENT_CAPACITY];
    unsigned index, count;
    uint32_t dropped, next;
};

/* RC/height validity flags are attached to each event, not themselves
 * triggers. Loss descent and the subsequent time-limited ramp are distinct. */
static inline bool stage_event_change(struct stage_log_state before, struct stage_log_state after)
{
    return (before.mode || after.mode) && (before.mode!=after.mode || before.reason!=after.reason ||
           ((before.flags^after.flags)&6u));
}
/* Queue operations are called under a short RTOS critical section. Prefer
 * recent stop and takeover events, and expose any evictions in the export. */
static inline void stage_event_push(struct stage_event_queue *q,struct stage_log_event e)
{
    if (q->count==STAGE_EVENT_CAPACITY) {
        q->index=(q->index+1u)%STAGE_EVENT_CAPACITY;
        q->count--;
        q->dropped++;
    }
    e.number=++q->next;
    q->item[(q->index+q->count)%STAGE_EVENT_CAPACITY]=e;
    q->count++;
}
static inline bool stage_event_pop(struct stage_event_queue *q,struct stage_log_event *e)
{
    if (!q->count) return false;
    *e=q->item[q->index];
    q->index=(q->index+1u)%STAGE_EVENT_CAPACITY;
    q->count--;
    return true;
}
static inline struct flash_log_record stage_event_record(const struct stage_log_event *e,uint32_t drops)
{
    return (struct flash_log_record){.kind=LOG_STAGE,.uptime_ms=e->ms,.reset_flags=e->from,
        .panic_code=e->to,.cfsr=e->reason,.hfsr=e->flags,.input_count=e->number,
        .motor_count=drops,.oled_count=e->height_mm,.motor_mask=e->motors,
        .dshot_errors=e->collective,.vdda_mv=e->receiver,.vin_mv=e->vin_mv};
}
#endif
