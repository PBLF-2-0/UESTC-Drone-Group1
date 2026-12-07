#include "sbus.h"

bool rc_fresh(uint32_t now, uint32_t last_frame, bool have_frame)
{ return have_frame && (uint32_t)(now - last_frame) <= RC_TIMEOUT_MS; }

struct rc_snapshot rc_hold_update(struct rc_hold *hold, const struct sbus_decoder *decoder,
                                  uint32_t overruns, uint32_t now)
{
    if (decoder->frames != hold->frames_seen) {
        hold->frames_seen = decoder->frames;
        hold->last_frame_ms = now;
        if (decoder->valid) {
            for (unsigned i = 0; i < 8; ++i) hold->channels[i] = decoder->channels[i];
            hold->last_valid_ms = now;
            hold->have_valid = true;
            hold->failsafe = false;
        } else if (decoder->flags & SBUS_FAILSAFE) hold->failsafe = true;
    }
    const bool valid = hold->have_valid && !hold->failsafe && rc_fresh(now, hold->last_valid_ms, true);
    const bool fresh = rc_fresh(now, hold->last_frame_ms, decoder->frames != 0u);
    struct rc_snapshot sample = {
        .frames = decoder->frames, .rejected = decoder->rejected, .overruns = overruns,
        .last_tick = hold->last_valid_ms, .valid = valid, .sbus_flags = fresh ? decoder->flags : 0u
    };
    for (unsigned i = 0; i < 8; ++i) sample.channels[i] = valid ? hold->channels[i] : 0u;
    return sample;
}

enum { BIT_US = 10, FRAME_GAP_US = 600, FIRST_BYTE = 0x0f };

void sbus_reset_stream(struct sbus_decoder *decoder)
{
    decoder->length = 0;
    decoder->in_byte = false;
    decoder->synchronized = false;
    decoder->valid = false;
    decoder->flags = 0;
}

static void append_byte(struct sbus_decoder *decoder)
{
    if (!decoder->length && decoder->value != FIRST_BYTE) {
        ++decoder->rejected;
        sbus_reset_stream(decoder);
        return;
    }
    decoder->frame[decoder->length++] = decoder->value;
    if (decoder->length != SBUS_BYTES) return;
    decoder->synchronized = false;
    decoder->length = 0;
    if (decoder->frame[24] != 0u || (decoder->frame[23] & 0xf0u)) {
        ++decoder->rejected;
        decoder->valid = false;
        decoder->flags = 0;
        return;
    }
    ++decoder->frames;
    decoder->flags = decoder->frame[23] & (SBUS_LOST_FRAME | SBUS_FAILSAFE);
    decoder->valid = decoder->flags == 0u;
    if (!decoder->valid) return;
    for (unsigned channel = 0; channel < 8; ++channel) {
        const unsigned offset = channel * 11u;
        const uint8_t *bytes = decoder->frame + 1u + offset / 8u;
        const uint32_t packed = bytes[0] | (uint32_t)bytes[1] << 8 | (uint32_t)bytes[2] << 16;
        const int32_t raw = (int32_t)((packed >> (offset % 8u)) & 0x7ffu);
        /* Preserve the microsecond-equivalent channel API. */
        decoder->channels[channel] = (uint16_t)(1000 + (raw - 172) * 1000 / 1639);
    }
}

void sbus_advance(struct sbus_decoder *decoder, uint32_t tick_us)
{
    while (decoder->in_byte && (int32_t)(tick_us - decoder->next_bit) >= 0) {
        const bool value = !decoder->level; /* An inverted wire is idle-low. */
        const unsigned bit = decoder->bit++;
        decoder->next_bit += BIT_US;
        if ((bit == 0 && value) || (bit == 9 && value != decoder->parity) ||
            (bit >= 10 && !value)) {
            ++decoder->rejected;
            sbus_reset_stream(decoder);
        } else if (bit > 0 && bit < 9 && value) {
            decoder->value |= (uint8_t)(1u << (bit - 1u));
            decoder->parity ^= 1u;
        } else if (bit == 11) {
            decoder->in_byte = false;
            append_byte(decoder);
        }
    }
}

void sbus_edge(struct sbus_decoder *decoder, uint32_t tick_us)
{
    sbus_advance(decoder, tick_us - 1u);
    if (!decoder->have_edge || tick_us - decoder->last_edge >= FRAME_GAP_US) {
        if (decoder->synchronized && decoder->length) {
            ++decoder->rejected;
            decoder->valid = false;
            decoder->flags = 0;
        }
        decoder->synchronized = decoder->have_edge;
        decoder->length = 0;
        decoder->in_byte = false;
        decoder->level = false;
    }
    decoder->have_edge = true;
    decoder->last_edge = tick_us;
    decoder->level = !decoder->level;
    if (decoder->synchronized && !decoder->in_byte && decoder->level) {
        decoder->in_byte = true;
        decoder->next_bit = tick_us + BIT_US / 2u;
        decoder->bit = decoder->value = decoder->parity = 0;
    }
}
