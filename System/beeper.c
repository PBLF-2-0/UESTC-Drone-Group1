#include "beeper.h"
#include "stage_control.h"

static void load(struct beeper *b, uint8_t pattern, unsigned n, uint16_t tone, uint16_t gap, uint32_t now)
{
    b->playing = pattern; b->step = 0; b->steps = (uint8_t)n;
    for (unsigned i = 0; i < 3u; ++i) { b->tone[i] = tone; b->gap[i] = gap; }
    b->next_ms = now;
}

/* One-shot patterns in priority order. */
static bool start_pending(struct beeper *b, uint32_t now)
{
    static const uint8_t order[] = {BEEP_CRASH, BEEP_STEPPED, BEEP_BATTERY, BEEP_DEGRADE, BEEP_RECOVER};
    for (unsigned i = 0; i < sizeof order; ++i) {
        const uint8_t p = order[i];
        if (!(b->pending & (1u << p))) continue;
        b->pending &= (uint8_t)~(1u << p);
        if (p == BEEP_STEPPED) load(b, p, 2u, BEEP_LONG_MS, BEEP_LONG_GAP_MS, now);
        else if (p == BEEP_BATTERY) load(b, p, 3u, BEEP_SHORT_MS, BEEP_SHORT_GAP_MS, now);
        else if (p == BEEP_RECOVER) load(b, p, 1u, BEEP_SHORT_MS, BEEP_SHORT_GAP_MS, now);
        else load(b, p, 1u, BEEP_LONG_MS, BEEP_LONG_GAP_MS, now);
        return true;
    }
    return false;
}

static void event(struct beeper *b, uint8_t pattern)
{
    b->pending |= (uint8_t)(1u << pattern);
    b->last = pattern;
    ++b->count;
}

uint16_t beeper_update(struct beeper *b, uint16_t events, const struct beeper_state *s, uint32_t now)
{
    if (events & STAGE_EV_CRASH) {
        event(b, BEEP_CRASH);
        b->repeat = 0;
        b->pending &= (uint8_t)(1u << BEEP_CRASH); /* the crash tone says it all */
    }
    if (events & STAGE_EV_RC_LOSS) { b->last = BEEP_RC_LOSS; ++b->count; b->repeat |= BEEP_REPEAT_RC_LOSS; }
    if (events & STAGE_EV_BATTERY_LAND) {
        event(b, BEEP_BATTERY);
        b->repeat |= BEEP_REPEAT_BATTERY; b->battery_due = now + BEEP_BATTERY_EVERY_MS;
    } else if (events & STAGE_EV_BATTERY_WARN) event(b, BEEP_BATTERY); /* the first level: the same three short, once */
    if (events & STAGE_EV_STEPPED) {
        event(b, BEEP_STEPPED);
        b->repeat |= BEEP_REPEAT_STEPPED; b->stepped_due = now + BEEP_STEPPED_EVERY_MS;
    } else if (events & STAGE_EV_DEGRADE) event(b, BEEP_DEGRADE);
    if (events & STAGE_EV_RECOVER) { event(b, BEEP_RECOVER); b->repeat &= (uint8_t)~BEEP_REPEAT_STEPPED; }
    /* Repeats end with the condition that started them. */
    if (!s->active) b->repeat = 0;
    if (!s->rc_loss) b->repeat &= (uint8_t)~BEEP_REPEAT_RC_LOSS;
    if (s->on_ground) b->repeat &= (uint8_t)~BEEP_REPEAT_STEPPED;
    if (b->playing == BEEP_RC_LOSS && !(b->repeat & BEEP_REPEAT_RC_LOSS)) b->playing = BEEP_NONE;

    if ((int32_t)(now - b->next_ms) < 0) return 0;
    if (b->playing && b->step < b->steps) {
        const unsigned i = b->step++;
        b->next_ms = now + b->tone[i] + b->gap[i];
        return b->tone[i];
    }
    b->playing = BEEP_NONE;
    if (start_pending(b, now)) return beeper_update(b, 0u, s, now);
    if (b->repeat & BEEP_REPEAT_RC_LOSS) {
        load(b, BEEP_RC_LOSS, 1u, BEEP_SLOW_ON_MS, BEEP_SLOW_OFF_MS, now);
    } else if ((b->repeat & BEEP_REPEAT_BATTERY) && (int32_t)(now - b->battery_due) >= 0) {
        b->battery_due = now + BEEP_BATTERY_EVERY_MS;
        load(b, BEEP_BATTERY, 3u, BEEP_SHORT_MS, BEEP_SHORT_GAP_MS, now);
    } else if ((b->repeat & BEEP_REPEAT_STEPPED) && (int32_t)(now - b->stepped_due) >= 0) {
        b->stepped_due = now + BEEP_STEPPED_EVERY_MS;
        load(b, BEEP_STEPPED, 1u, BEEP_SHORT_MS, BEEP_SHORT_GAP_MS, now);
    } else return 0;
    const unsigned i = b->step++;
    b->next_ms = now + b->tone[i] + b->gap[i];
    return b->tone[i];
}

void beeper_retry(struct beeper *b, uint32_t now)
{
    if (b->step) --b->step;
    b->next_ms = now + 5u;
}
