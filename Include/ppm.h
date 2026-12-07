#ifndef PPM_H
#define PPM_H

#include <stdbool.h>
#include <stdint.h>
#include "rc_input.h"

/* Standard CPPM / PPM-SUM decoder on TIM2_CH2 (PA1, rising-edge capture at 1 MHz).
 * Sync gap >= 3000 us starts a new frame; 4..8 channels of 750..2250 us are
 * clamped to 1000..2000 us and published in struct rc_snapshot. */
enum {
    PPM_SYNC_MIN_US = 3000u,
    PPM_PULSE_MIN_US = 750u,
    PPM_PULSE_MAX_US = 2250u,
    PPM_CLAMP_MIN_US = 1000u,
    PPM_CLAMP_MAX_US = 2000u,
    PPM_MIN_CHANNELS = 4u,
    PPM_MAX_CHANNELS = 8u
};

struct ppm_decoder {
    uint32_t last_edge, last_frame_ms, frames, rejected;
    uint16_t pending[PPM_MAX_CHANNELS];
    uint16_t channels[PPM_MAX_CHANNELS];
    uint8_t count;
    bool have_edge, synced, bad_frame, valid;
};

void ppm_reset(struct ppm_decoder *decoder);
void ppm_edge(struct ppm_decoder *decoder, uint32_t tick_us, uint32_t now_ms);
void ppm_capture_start(void);
bool ppm_capture_stop(void);
struct rc_snapshot ppm_capture_snapshot(void);

#endif
