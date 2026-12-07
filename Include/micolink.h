#ifndef MICOLINK_H
#define MICOLINK_H
#include <stdbool.h>
#include <stdint.h>
enum { MICOLINK_MAX_FRAME=71, MICOLINK_RANGE_PAYLOAD=20 };
/* Wire units are retained: flow is cm/s at 1 m, NOT height-corrected speed. */
struct micolink_sample {
    uint32_t sensor_time_ms, distance_mm, received_ms, samples;
    int16_t flow_x, flow_y;
    uint8_t device_id, system_id, sequence;
    uint8_t strength, precision, tof_status, flow_quality, flow_status;
};
struct micolink_stats {
    uint32_t frames, samples, checksum_errors, length_errors, ignored_frames;
    uint32_t timeouts, stream_resets;
};
struct micolink_parser {
    uint8_t bytes[MICOLINK_MAX_FRAME];
    unsigned used;
    uint32_t last_byte_ms;
    struct micolink_stats stats;
};
void micolink_init(struct micolink_parser *parser);
/* Discard a partial frame after UART loss; keep diagnostics. */
void micolink_reset_stream(struct micolink_parser *parser);
void micolink_expire(struct micolink_parser *parser, uint32_t now_ms);
/* Task/host context only. Returns true only for a validated 0x0f/0/0x51/20 frame. */
bool micolink_feed(struct micolink_parser *parser, uint8_t byte, uint32_t now_ms,
                   struct micolink_sample *sample);
bool micolink_fresh(const struct micolink_sample *sample, uint32_t now_ms);
bool micolink_range_valid(const struct micolink_sample *sample, uint32_t now_ms);
bool micolink_flow_valid(const struct micolink_sample *sample, uint32_t now_ms);
#endif
