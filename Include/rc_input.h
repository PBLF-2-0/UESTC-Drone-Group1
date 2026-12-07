#ifndef RC_INPUT_H
#define RC_INPUT_H
#include <stdbool.h>
#include <stdint.h>
/* The only receiver path: SBUS on PA1, captured by TIM2_CH2 into a DMA ring.
 * Channels are CH1-CH8 in microseconds; zero while the link is not valid. */
/* A frame is fresh this long (telemetry, the bench CH8 stop). The flight
 * controller declares a receiver loss only after RC_LOSS_MS (parameter 106,
 * default 500 ms, stage_radio_frame), holding the last command meanwhile. */
#define RC_TIMEOUT_MS 100u
/* Protocol code kept in the T/R telemetry and flash stage-event frames (1 was PPM). */
#define RC_PROTOCOL_SBUS 2u
struct rc_snapshot { uint16_t channels[8]; uint32_t frames, rejected, overruns, last_tick; bool valid; uint8_t sbus_flags; };
bool rc_fresh(uint32_t now, uint32_t last_frame, bool have_frame);
#endif
