#ifndef SBUS_H
#define SBUS_H
#include <stdbool.h>
#include <stdint.h>
#include "rc_input.h"

enum { SBUS_BYTES = 25, SBUS_LOST_FRAME = 0x04, SBUS_FAILSAFE = 0x08 };
struct sbus_decoder {
    uint32_t last_edge, next_bit, frames, rejected;
    uint16_t channels[8];
    uint8_t frame[SBUS_BYTES], length, bit, value, parity, flags;
    bool have_edge, level, in_byte, synchronized, valid;
};
void sbus_reset_stream(struct sbus_decoder *decoder);
void sbus_edge(struct sbus_decoder *decoder, uint32_t tick_us);
void sbus_advance(struct sbus_decoder *decoder, uint32_t tick_us);
/* Link-level view of the decoder: a corrupted or lost frame keeps the last valid
 * command for up to RC_TIMEOUT_MS; a receiver failsafe frame ends it at once. */
struct rc_hold {
    uint32_t frames_seen, last_frame_ms, last_valid_ms;
    uint16_t channels[8];
    bool have_valid, failsafe;
};
struct rc_snapshot rc_hold_update(struct rc_hold *hold, const struct sbus_decoder *decoder,
                                  uint32_t overruns, uint32_t now);
void sbus_capture_start(void);
bool sbus_capture_stop(void);
struct rc_snapshot sbus_capture_snapshot(void);
#endif
