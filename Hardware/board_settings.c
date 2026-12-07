#include "board_settings.h"
#include <stddef.h>
#include "crc32.h"

/* Table CRC-32 (crc32.h): same values as the former bitwise loop. */
static uint32_t crc_step(uint32_t crc, const uint8_t *bytes, size_t length) { return crc32_step(crc, bytes, length); }
uint32_t board_settings_crc(const uint8_t *bytes, size_t length) { return crc32_bytes(bytes, length); }

static void put16(uint8_t **p, uint32_t v) { (*p)[0] = (uint8_t)v; (*p)[1] = (uint8_t)(v >> 8); *p += 2; }
static void put32(uint8_t **p, uint32_t v) { put16(p, v); put16(p, v >> 16); }
static uint16_t get16(const uint8_t **p) { const uint16_t v = (uint16_t)((*p)[0] | (*p)[1] << 8); *p += 2; return v; }
static uint32_t get32(const uint8_t **p) { const uint32_t lo = get16(p); return lo | (uint32_t)get16(p) << 16; }

void board_settings_defaults(struct board_settings *s)
{
    static const uint16_t gains[9] = {130, 100, 3, 130, 100, 3, 200, 50, 0};
    *s = (struct board_settings){.setup = {.channel = {1, 2, 6, 4, 0, 3}}, .cells = 3u,
        .led_brightness = LED_BRIGHTNESS_AUTO, .led_indicators = LED_SHOW_ALL,
        .screen_timeout = SCREEN_TIMEOUT_DEFAULT};
    for (unsigned i = 0; i < 9u; ++i) s->gains[i] = gains[i];
    for (unsigned i = 0; i < STAGE_PARAM_COUNT; ++i) s->param[i] = stage_param_info[i].def;
    sensor_cal_identity(&s->cal);
}
/* IEEE-754 bits through a union (freestanding: no memcpy). */
union float_bits { float f; uint32_t u; };
static void putf(uint8_t **p, float f) { const union float_bits b = {.f = f}; put32(p, b.u); }
static float getf(const uint8_t **p) { const union float_bits b = {.u = get32(p)}; return b.f; }

static bool map_valid(const struct stage_setup *s)
{
    unsigned used = 0;
    for (unsigned i = 0; i < 6u; ++i) {
        const unsigned ch = s->channel[i];
        if (!ch && i >= 4u) continue;
        if (ch < 1u || ch > 8u || (used & (1u << ch))) return false;
        used |= 1u << ch;
    }
    return s->reverse <= 63u && s->takeover <= 8u && !(s->takeover && (used & (1u << s->takeover)));
}

bool board_settings_valid(const struct board_settings *s)
{
    const struct stage_setup *u = &s->setup;
    for (unsigned i = 0; i < 9u; ++i) if (s->gains[i] > 20000u) return false;
    if (!map_valid(u)) return false;
    if (u->hover && (u->hover < 50u || u->hover > 800u)) return false;
    if (u->ground && (u->ground < STAGE_RANGE_MIN_MM || u->ground > 500u)) return false;
    if (u->flow_micro > 1000000u || u->flow_axis > 7u || u->flow_protocol > 3u ||
        (u->flow_verified && (!u->flow_micro || !u->flow_protocol))) return false;
    for (unsigned i = 0; i < 3u; ++i) if (u->offset_mm[i] < -1000 || u->offset_mm[i] > 1000) return false;
    for (unsigned i = 0; i < 2u; ++i) if (u->trim_cdeg[i] < -STAGE_TRIM_MAX_CDEG || u->trim_cdeg[i] > STAGE_TRIM_MAX_CDEG) return false;
    if (s->led_brightness > LED_BRIGHTNESS_MAX || s->led_indicators > LED_SHOW_ALL ||
        s->screen_timeout > SCREEN_TIMEOUT_ALWAYS) return false;
    for (unsigned i = 0; i < STAGE_PARAM_COUNT; ++i)
        if (s->param[i] < stage_param_info[i].min || s->param[i] > stage_param_info[i].max) return false;
    const struct sensor_calibration *c = &s->cal;
    if (c->flags > (SENSOR_CAL_ACCEL | SENSOR_CAL_MAG) ||
        ((c->flags & SENSOR_CAL_ACCEL) && !sensor_cal_accel_plausible(c->accel_bias, c->accel_scale)) ||
        ((c->flags & SENSOR_CAL_MAG) && !sensor_cal_mag_plausible(c->mag_offset, c->mag_scale))) return false;
    return stage_tuning_valid(&u->tuning) && (s->cells == 3u || s->cells == 4u);
}

void board_settings_pack(const struct board_settings *s, uint8_t out[SETTINGS_PAYLOAD])
{
    const struct stage_setup *u = &s->setup;
    uint8_t *p = out;
    for (unsigned i = 0; i < 9u; ++i) put16(&p, s->gains[i]);
    for (unsigned i = 0; i < 5u; ++i) *p++ = u->channel[i];
    *p++ = u->reverse; *p++ = u->takeover;
    *p++ = u->flow_axis; *p++ = u->flow_protocol; *p++ = u->flow_verified ? 1u : 0u;
    put16(&p, u->hover); put16(&p, u->ground);
    for (unsigned i = 0; i < 3u; ++i) put16(&p, (uint16_t)u->offset_mm[i]);
    put32(&p, u->flow_micro);
    for (unsigned i = 0; i < 2u; ++i) put16(&p, (uint16_t)u->trim_cdeg[i]);
    for (unsigned g = 0; g < 7u; ++g) for (unsigned k = 0; k < 4u; ++k) put16(&p, u->tuning.value[g][k]);
    put16(&p, u->tuning.wind_gain);
    *p++ = s->ch8_stop ? 1u : 0u; *p++ = s->cells;
    *p++ = s->led_brightness; *p++ = s->led_indicators; *p++ = s->screen_timeout; *p++ = u->channel[5];
    put16(&p, STAGE_PARAM_COUNT);
    for (unsigned i = 0; i < STAGE_PARAM_SLOTS; ++i) put16(&p, i < STAGE_PARAM_COUNT ? (uint16_t)s->param[i] : 0u);
    /* v5: calibrations. An absent part is packed as the identity. */
    const struct sensor_calibration *c = &s->cal;
    const bool accel = (c->flags & SENSOR_CAL_ACCEL) != 0u, mag = (c->flags & SENSOR_CAL_MAG) != 0u;
    *p++ = c->flags; *p++ = 0u;
    for (unsigned i = 0; i < 3u; ++i) putf(&p, accel ? c->accel_bias[i] : 0.f);
    for (unsigned i = 0; i < 3u; ++i) putf(&p, accel ? c->accel_scale[i] : 1.f);
    for (unsigned i = 0; i < 3u; ++i) putf(&p, mag ? c->mag_offset[i] : 0.f);
    for (unsigned i = 0; i < 3u; ++i) putf(&p, mag ? c->mag_scale[i] : 1.f);
    put16(&p, accel ? c->accel_residual : 0u); put16(&p, mag ? c->mag_residual : 0u);
}

bool board_settings_unpack(const uint8_t in[SETTINGS_PAYLOAD], struct board_settings *s)
{
    struct board_settings r = {0};
    struct stage_setup *u = &r.setup;
    const uint8_t *p = in;
    for (unsigned i = 0; i < 9u; ++i) r.gains[i] = get16(&p);
    for (unsigned i = 0; i < 5u; ++i) u->channel[i] = *p++;
    u->reverse = *p++; u->takeover = *p++;
    u->flow_axis = *p++; u->flow_protocol = *p++;
    if (*p > 1u) return false;
    u->flow_verified = *p++ != 0u;
    u->hover = get16(&p); u->ground = get16(&p);
    for (unsigned i = 0; i < 3u; ++i) u->offset_mm[i] = (int16_t)get16(&p);
    u->flow_micro = get32(&p);
    for (unsigned i = 0; i < 2u; ++i) u->trim_cdeg[i] = (int16_t)get16(&p);
    for (unsigned g = 0; g < 7u; ++g) for (unsigned k = 0; k < 4u; ++k) u->tuning.value[g][k] = get16(&p);
    u->tuning.wind_gain = get16(&p);
    if (*p > 1u) return false;
    r.ch8_stop = *p++ != 0u;
    r.cells = *p++;
    r.led_brightness = *p++; r.led_indicators = *p++; r.screen_timeout = *p++;
    u->channel[5] = *p++; /* lift stick, formerly a reserved zero byte */
    const bool before_v3 = !(p[0] | p[1]); /* v1/v2 copies carry no parameter count */
    if (!u->channel[5] && before_v3) {
        /* Records written before the lift stick existed: take CH3 when free. */
        bool free3 = u->takeover != 3u;
        for (unsigned i = 0; i < 5u; ++i) if (u->channel[i] == 3u) free3 = false;
        if (free3) u->channel[5] = 3u;
    }
    /* Parameters: ids written by this or an older firmware are taken when in
     * range; newer ids, and any out-of-range value, take their defaults. */
    const unsigned stored = get16(&p);
    for (unsigned i = 0; i < STAGE_PARAM_SLOTS; ++i) {
        const int16_t value = (int16_t)get16(&p);
        if (i >= STAGE_PARAM_COUNT) continue;
        const struct stage_param_info *info = &stage_param_info[i];
        r.param[i] = i < stored && value >= info->min && value <= info->max ? value : info->def;
    }
    /* v5 calibrations; a v1-v4 copy reads flags 0 here (identity). */
    {
        struct sensor_calibration *c = &r.cal;
        sensor_cal_identity(c);
        const uint8_t flags = *p++;
        ++p;
        float f[12];
        for (unsigned i = 0; i < 12u; ++i) f[i] = getf(&p);
        const uint16_t accel_residual = get16(&p), mag_residual = get16(&p);
        if (flags & ~(unsigned)(SENSOR_CAL_ACCEL | SENSOR_CAL_MAG)) return false;
        if (flags & SENSOR_CAL_ACCEL) {
            for (unsigned i = 0; i < 3u; ++i) { c->accel_bias[i] = f[i]; c->accel_scale[i] = f[3u + i]; }
            c->accel_residual = accel_residual;
        }
        if (flags & SENSOR_CAL_MAG) {
            for (unsigned i = 0; i < 3u; ++i) { c->mag_offset[i] = f[6u + i]; c->mag_scale[i] = f[9u + i]; }
            c->mag_residual = mag_residual;
        }
        /* An implausible calibration is dropped, not the whole copy. */
        c->flags = flags;
        if ((flags & SENSOR_CAL_ACCEL) && !sensor_cal_accel_plausible(c->accel_bias, c->accel_scale)) {
            const struct sensor_calibration keep = *c;
            sensor_cal_identity(c);
            c->flags = keep.flags & (uint8_t)~SENSOR_CAL_ACCEL;
            for (unsigned i = 0; i < 3u; ++i) { c->mag_offset[i] = keep.mag_offset[i]; c->mag_scale[i] = keep.mag_scale[i]; }
            c->mag_residual = keep.mag_residual;
        }
        if ((c->flags & SENSOR_CAL_MAG) && !sensor_cal_mag_plausible(c->mag_offset, c->mag_scale)) {
            c->flags &= (uint8_t)~SENSOR_CAL_MAG;
            for (unsigned i = 0; i < 3u; ++i) { c->mag_offset[i] = 0.f; c->mag_scale[i] = 1.f; }
            c->mag_residual = 0;
        }
    }
    /* The height knob and the mode switch keep channels of their own: one
     * that collides with the stored map (an older record meeting a newer
     * default) is set to none, to be assigned again on the radio page. */
    static const enum stage_param_id own[2] = {PARAM_HEIGHT_KNOB_CH, PARAM_MODE_SWITCH_CH};
    for (unsigned k = 0; k < 2u; ++k) {
        const int16_t ch = r.param[own[k]];
        bool clash = ch && (ch == u->takeover || (k && ch == r.param[own[0]]));
        for (unsigned i = 0; i < 6u; ++i) if (ch && ch == u->channel[i]) clash = true;
        if (clash) r.param[own[k]] = 0;
    }
    if ((size_t)(p - in) != SETTINGS_PAYLOAD || !board_settings_valid(&r)) return false;
    *s = r;
    return true;
}

static uint32_t sector(unsigned index) { return SETTINGS_BASE + index * W25Q128_SECTOR_SIZE; }

static unsigned payload_size(uint16_t version)
{
    return version == 1u ? SETTINGS_PAYLOAD_V1 : version == 2u ? SETTINGS_PAYLOAD_V2 :
           version == 3u ? SETTINGS_PAYLOAD_V3 : version == 4u ? SETTINGS_PAYLOAD_V4 :
           version == 5u ? SETTINGS_PAYLOAD_V5 : version == 6u ? SETTINGS_PAYLOAD_V6 :
           version == 7u ? SETTINGS_PAYLOAD_V7 : SETTINGS_PAYLOAD;
}

/* Streaming CRC probe using a 64 B stack chunk (zero static scratch SRAM).
 * 1: valid record; 0: no record or damaged; -1: SPI failure. */
static int probe_copy(unsigned index, uint32_t *sequence)
{
    uint8_t head[12], tail[4], chunk[64];
    if (w25q128_read(sector(index), head, sizeof head) != FLASH_OK) return -1;
    const uint8_t *p = head;
    const uint32_t magic = get32(&p);
    const uint16_t version = get16(&p), length = get16(&p);
    *sequence = get32(&p);
    const unsigned size = payload_size(version);
    if (magic != SETTINGS_MAGIC || version < 1u || version > SETTINGS_VERSION || length != 12u + size + 4u) return 0;
    uint32_t crc = crc_step(UINT32_MAX, head, sizeof head);
    for (unsigned off = 0; off < size; off += sizeof chunk) {
        unsigned part = size - off;
        if (part > sizeof chunk) part = sizeof chunk;
        if (w25q128_read(sector(index) + 12u + off, chunk, part) != FLASH_OK) return -1;
        crc = crc_step(crc, chunk, part);
    }
    if (w25q128_read(sector(index) + 12u + size, tail, sizeof tail) != FLASH_OK) return -1;
    const uint8_t *t = tail;
    return get32(&t) == ~crc ? 1 : 0;
}

/* Streaming read-back verification after save: header + byte-for-byte payload + CRC. */
static bool verify_copy(unsigned index, const uint8_t payload[SETTINGS_PAYLOAD], uint32_t expected_seq)
{
    uint8_t head[12], tail[4], chunk[64];
    if (w25q128_read(sector(index), head, sizeof head) != FLASH_OK) return false;
    const uint8_t *p = head;
    if (get32(&p) != SETTINGS_MAGIC || get16(&p) != SETTINGS_VERSION ||
        get16(&p) != SETTINGS_RECORD || get32(&p) != expected_seq) return false;
    uint32_t crc = crc_step(UINT32_MAX, head, sizeof head);
    for (unsigned off = 0; off < SETTINGS_PAYLOAD; off += sizeof chunk) {
        unsigned part = SETTINGS_PAYLOAD - off;
        if (part > sizeof chunk) part = sizeof chunk;
        if (w25q128_read(sector(index) + 12u + off, chunk, part) != FLASH_OK) return false;
        for (unsigned i = 0; i < part; ++i)
            if (chunk[i] != payload[off + i]) return false;
        crc = crc_step(crc, chunk, part);
    }
    if (w25q128_read(sector(index) + 12u + SETTINGS_PAYLOAD, tail, sizeof tail) != FLASH_OK) return false;
    const uint8_t *t = tail;
    return get32(&t) == ~crc;
}

/* 1: valid record; 0: no record or damaged; -1: SPI failure. */
static int read_copy(unsigned index, uint8_t payload[SETTINGS_PAYLOAD], uint32_t *sequence)
{
    uint8_t head[12], tail[4];
    if (w25q128_read(sector(index), head, sizeof head) != FLASH_OK) return -1;
    const uint8_t *p = head;
    const uint32_t magic = get32(&p);
    const uint16_t version = get16(&p), length = get16(&p);
    *sequence = get32(&p);
    /* v1 copies lack the peripheral preferences, v2 copies the parameters,
     * v3 copies hold 64 parameter slots (one page), v4 copies lack the
     * calibrations. */
    const unsigned size = payload_size(version);
    if (magic != SETTINGS_MAGIC || version < 1u || version > SETTINGS_VERSION || length != 12u + size + 4u) return 0;
    if (w25q128_read(sector(index) + 12u, payload, size) != FLASH_OK ||
        w25q128_read(sector(index) + 12u + size, tail, sizeof tail) != FLASH_OK) return -1;
    const uint8_t *t = tail;
    if (get32(&t) != ~crc_step(crc_step(UINT32_MAX, head, sizeof head), payload, size)) return 0;
    if (size == SETTINGS_PAYLOAD_V1) {
        payload[SETTINGS_PAYLOAD_V1] = LED_BRIGHTNESS_AUTO;
        payload[SETTINGS_PAYLOAD_V1 + 1u] = LED_SHOW_ALL;
        payload[SETTINGS_PAYLOAD_V1 + 2u] = SCREEN_TIMEOUT_DEFAULT;
        payload[SETTINGS_PAYLOAD_V1 + 3u] = 0u;
    }
    /* v5: 96 slots, v6: 128 slots, v7: 160 slots, v8: 256 slots; calibrations follow. */
    /* A copy of an older layout holds only its own slots: its stored count is
     * capped to them, so the newer ids take their defaults. */
    if (size >= SETTINGS_PAYLOAD_V3) {
        const unsigned slots = size == SETTINGS_PAYLOAD_V3 ? STAGE_PARAM_SLOTS_V3 :
                               size == SETTINGS_PAYLOAD_V4 || size == SETTINGS_PAYLOAD_V5 ? STAGE_PARAM_SLOTS_V4 :
                               size == SETTINGS_PAYLOAD_V6 ? STAGE_PARAM_SLOTS_V6 :
                               size == SETTINGS_PAYLOAD_V7 ? STAGE_PARAM_SLOTS_V7 : STAGE_PARAM_SLOTS;
        const unsigned count = payload[SETTINGS_PAYLOAD_V2] | (unsigned)payload[SETTINGS_PAYLOAD_V2 + 1u] << 8;
        if (count > slots) { payload[SETTINGS_PAYLOAD_V2] = (uint8_t)slots; payload[SETTINGS_PAYLOAD_V2 + 1u] = (uint8_t)(slots >> 8); }
    }
    if (size == SETTINGS_PAYLOAD_V5 || size == SETTINGS_PAYLOAD_V6 || size == SETTINGS_PAYLOAD_V7) {
        /* The calibrations follow the slots of that layout: move them behind ours. */
        const unsigned end = size - SETTINGS_CAL_BYTES;
        for (unsigned i = SETTINGS_CAL_BYTES; i-- > 0u;) payload[SETTINGS_PARAMS_END + i] = payload[end + i];
        for (unsigned i = end; i < SETTINGS_PARAMS_END; ++i) payload[i] = 0u;
        return 1;
    }
    /* Missing slots read as zero; the stored count makes them defaults. */
    for (unsigned i = size > SETTINGS_PAYLOAD_V2 ? size : SETTINGS_PAYLOAD_V2; i < SETTINGS_PAYLOAD; ++i) payload[i] = 0u;
    return 1;
}

/* A page program never crosses a page boundary: split at each one. */
static enum flash_result program(uint32_t address, const uint8_t *data, unsigned length)
{
    while (length) {
        unsigned part = W25Q128_PAGE_SIZE - address % W25Q128_PAGE_SIZE;
        if (part > length) part = length;
        const enum flash_result result = w25q128_program_page(address, data, part);
        if (result != FLASH_OK) return result;
        address += part; data += part; length -= part;
    }
    return FLASH_OK;
}

/* Finds the newest valid sector without buffering a full payload. */
static int find_newest(uint32_t *sequence, unsigned *index)
{
    int found = 0;
    for (unsigned i = 0; i < SETTINGS_SECTORS; ++i) {
        uint32_t seq = 0;
        const int state = probe_copy(i, &seq);
        if (state < 0) return -1;
        if (state && (!found || (int32_t)(seq - *sequence) > 0)) { *sequence = seq; *index = i; found = 1; }
    }
    return found;
}

int board_settings_read_newest(uint8_t payload[SETTINGS_PAYLOAD], uint32_t *sequence)
{
    unsigned index = 0;
    *sequence = 0;
    const int found = find_newest(sequence, &index);
    if (found <= 0) return found;
    uint32_t seq = 0;
    const int state = read_copy(index, payload, &seq);
    if (state < 0) return -1;
    return state && seq == *sequence ? 1 : 0;
}

enum settings_source board_settings_load(struct board_settings *s, uint32_t *sequence)
{
    uint8_t payload[SETTINGS_PAYLOAD];
    board_settings_defaults(s);
    const int found = board_settings_read_newest(payload, sequence);
    if (found < 0) return SETTINGS_NO_FLASH;
    if (!found) return SETTINGS_DEFAULTS;
    return board_settings_unpack(payload, s) ? SETTINGS_STORED : SETTINGS_REJECTED;
}

enum flash_result board_settings_save(const uint8_t payload[SETTINGS_PAYLOAD], uint32_t *sequence)
{
    uint32_t newest = 0;
    unsigned index = 1u; /* With no valid copy the first save goes to sector 0. */
    const int found = find_newest(&newest, &index);
    if (found < 0) return FLASH_IO;
    const unsigned target = found ? index ^ 1u : 0u;
    uint8_t head[12], tail[4];
    uint8_t *p = head;
    put32(&p, SETTINGS_MAGIC); put16(&p, SETTINGS_VERSION); put16(&p, SETTINGS_RECORD);
    put32(&p, newest + 1u);
    p = tail;
    put32(&p, ~crc_step(crc_step(UINT32_MAX, head, sizeof head), payload, SETTINGS_PAYLOAD));
    enum flash_result result = w25q128_erase_sector(sector(target));
    if (result == FLASH_OK) result = program(sector(target), head, sizeof head);
    if (result == FLASH_OK) result = program(sector(target) + 12u, payload, SETTINGS_PAYLOAD);
    if (result == FLASH_OK) result = program(sector(target) + 12u + SETTINGS_PAYLOAD, tail, sizeof tail);
    if (result != FLASH_OK) return result;
    if (!verify_copy(target, payload, newest + 1u)) return FLASH_VERIFY;
    *sequence = newest + 1u;
    return FLASH_OK;
}
