#ifndef MTF02_MSP_H
#define MTF02_MSP_H
#include <stdbool.h>
#include <stdint.h>
/* MSP v2 sensor messages use raw optical motion, NOT MicoLink cm/s.
 * Range and flow arrive separately: never use one's timestamp for the other.
 */
struct mtf02_msp_sample {
    int32_t distance_mm, motion_x, motion_y;
    uint32_t range_ms, flow_ms, range_samples, flow_samples;
    uint8_t range_quality, flow_quality;
};
struct mtf02_msp_stats {
    uint32_t frames, crc_errors, length_errors, ignored_frames, timeouts;
};
struct mtf02_msp_parser {
    uint8_t bytes[73];
    unsigned used;
    uint32_t last_ms;
    struct mtf02_msp_sample sample;
    struct mtf02_msp_stats stats;
};
void mtf02_msp_init(struct mtf02_msp_parser *p);
void mtf02_msp_expire(struct mtf02_msp_parser *p, uint32_t now);
/* Returns true only for a CRC-valid supported message. Task context only. */
bool mtf02_msp_feed(struct mtf02_msp_parser *p, uint8_t byte, uint32_t now);
bool mtf02_msp_range_valid(const struct mtf02_msp_sample *s, uint32_t now);
bool mtf02_msp_flow_valid(const struct mtf02_msp_sample *s, uint32_t now);
#endif
