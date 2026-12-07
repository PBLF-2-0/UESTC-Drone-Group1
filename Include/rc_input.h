#ifndef RC_INPUT_H
#define RC_INPUT_H
#include <stdbool.h>
#include <stdint.h>
/* Receiver path on PA1, captured by TIM2_CH2 into a DMA ring (SBUS or PPM).
 * Channels are CH1-CH8 in microseconds; zero while the link is not valid. */
/* A frame is fresh this long (telemetry, the bench CH8 stop). The flight
 * controller declares a receiver loss only after RC_LOSS_MS (parameter 106,
 * default 500 ms, stage_radio_frame), holding the last command meanwhile. */
#define RC_TIMEOUT_MS 100u
/* Protocol codes in telemetry and flight-log event frames. */
#define RC_PROTOCOL_PPM 1u
#define RC_PROTOCOL_SBUS 2u
#ifndef RC_MODE_PPM
#define RC_MODE_PPM 0
#endif
#if RC_MODE_PPM
#define RC_ACTIVE_PROTOCOL RC_PROTOCOL_PPM
#else
#define RC_ACTIVE_PROTOCOL RC_PROTOCOL_SBUS
#endif
struct rc_snapshot { uint16_t channels[8]; uint32_t frames, rejected, overruns, last_tick; bool valid; uint8_t sbus_flags; };
bool rc_fresh(uint32_t now, uint32_t last_frame, bool have_frame);
#endif
