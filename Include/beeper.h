#ifndef BEEPER_H
#define BEEPER_H
/* Flight beeper: a non-blocking rhythm state machine over the board buzzer.
 * The motor task feeds it the controller's STAGE_EV_* bits and a little run
 * state every loop; it answers with the length of a tone to start now
 * (board_bench_tone), never waits.
 *
 *   degrade, still automatic            one long
 *   fell to stepped thrust              two long, then one short every 3 s
 *                                       until a recovery, the ground or the end
 *   sensor recovered                    one short
 *   low battery warning (parameter 41)  three short, once
 *   low battery, automatic landing      three short, repeated every 5 s
 *   receiver lost, failsafe descent     slow continuous: 400 ms on, 800 ms off
 *                                       while the receiver is lost
 *   tipped over or tumbled, stopped     one long
 * Step tests (STAGE_EV_STEPTEST) are silent. A physical switch mutes the
 * buzzer; there is no software switch. */
#include <stdbool.h>
#include <stdint.h>

enum beep_pattern {
    BEEP_NONE, BEEP_DEGRADE, BEEP_STEPPED, BEEP_RECOVER, BEEP_BATTERY, BEEP_RC_LOSS, BEEP_CRASH
};
enum {
    BEEP_LONG_MS = 600, BEEP_SHORT_MS = 120, BEEP_LONG_GAP_MS = 300, BEEP_SHORT_GAP_MS = 150,
    BEEP_STEPPED_EVERY_MS = 3000, BEEP_BATTERY_EVERY_MS = 5000,
    BEEP_SLOW_ON_MS = 400, BEEP_SLOW_OFF_MS = 800,
    /* repeat mask (station display) */
    BEEP_REPEAT_STEPPED = 1, BEEP_REPEAT_BATTERY = 2, BEEP_REPEAT_RC_LOSS = 4
};
struct beeper_state {
    bool active;     /* a stage run is active (preview included) */
    bool rc_loss;    /* the controller is in its receiver-loss descent */
    bool on_ground;  /* resting on the ground */
};
struct beeper {
    uint8_t pending;              /* one-shot patterns waiting, bit = pattern */
    uint8_t repeat;               /* BEEP_REPEAT_* */
    uint8_t playing, step, steps; /* pattern, step being played, its steps */
    uint16_t tone[3], gap[3];
    uint32_t next_ms, stepped_due, battery_due;
    uint8_t last;                 /* last pattern started by an event */
    uint16_t count;               /* patterns started by events (station sync) */
};
/* Returns the tone (ms) to start now, 0 none. */
uint16_t beeper_update(struct beeper *b, uint16_t events, const struct beeper_state *s, uint32_t now);
/* The buzzer refused the tone just returned (previous one still running):
 * play the same step again on the next update. */
void beeper_retry(struct beeper *b, uint32_t now);
#endif
