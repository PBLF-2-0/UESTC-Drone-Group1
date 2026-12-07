/* MicoLink optical-flow/ToF protocol parser.
 * No packed-struct casts: decode little-endian fields explicitly.
 */
#include "micolink.h"
static uint32_t u32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8) |
           ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}
static int16_t i16le(const uint8_t *p)
{
    uint32_t value=(uint32_t)p[0] | ((uint32_t)p[1]<<8);
    return (int16_t)(value<32768u ? (int32_t)value : (int32_t)value-65536);
}
static void discard(struct micolink_parser *p, unsigned n)
{
    p->used-=n;
    for (unsigned i=0;i<p->used;++i) p->bytes[i]=p->bytes[i+n];
}
void micolink_init(struct micolink_parser *p) { *p=(struct micolink_parser){0}; }
void micolink_reset_stream(struct micolink_parser *p)
{
    p->used=0; ++p->stats.stream_resets;
}
void micolink_expire(struct micolink_parser *p, uint32_t now)
{
    /* Normal 27-byte frame takes 2.35 ms at 115200. Unsigned wrap is intentional. */
    if (p->used && (uint32_t)(now-p->last_byte_ms)>=100u) {
        p->used=0; ++p->stats.timeouts;
    }
}
bool micolink_feed(struct micolink_parser *p,uint8_t byte,uint32_t now,
                   struct micolink_sample *sample)
{
    bool updated=false;
    micolink_expire(p,now); p->last_byte_ms=now;
    p->bytes[p->used++]=byte;
    /* Every failed candidate advances one byte, retaining embedded frame heads.
     * Work is bounded by 71 bytes; never run this in an ISR.
     */
    while (p->used) {
        if (p->bytes[0]!=0xefu) { discard(p,1); continue; }
        if (p->used<6u) break;
        unsigned len=p->bytes[5];
        if (len>64u) { ++p->stats.length_errors; discard(p,1); continue; }
        unsigned total=len+7u;
        if (p->used<total) break;
        uint8_t sum=0;
        for (unsigned i=0;i<total-1u;++i) sum=(uint8_t)(sum+p->bytes[i]);
        if (sum!=p->bytes[total-1u]) {
            ++p->stats.checksum_errors; discard(p,1); continue;
        }
        ++p->stats.frames;
        if (p->bytes[1]==0x0fu && p->bytes[2]==0u && p->bytes[3]==0x51u) {
            if (len==MICOLINK_RANGE_PAYLOAD) {
                const uint8_t *v=p->bytes+6;
                struct micolink_sample s={0};
                s.sensor_time_ms=u32le(v); s.distance_mm=u32le(v+4);
                s.received_ms=now; s.samples=++p->stats.samples;
                s.device_id=p->bytes[1]; s.system_id=p->bytes[2]; s.sequence=p->bytes[4];
                s.strength=v[8]; s.precision=v[9]; s.tof_status=v[10];
                s.flow_x=i16le(v+12); s.flow_y=i16le(v+14);
                s.flow_quality=v[16]; s.flow_status=v[17];
                *sample=s; updated=true;
            } else ++p->stats.length_errors;
        } else ++p->stats.ignored_frames;
        discard(p,total);
    }
    return updated;
}
bool micolink_fresh(const struct micolink_sample *s,uint32_t now)
{
    return s->samples!=0u && (uint32_t)(now-s->received_ms)<200u;
}
bool micolink_range_valid(const struct micolink_sample *s,uint32_t now)
{
    /* Reference prose says >=10 mm; older diagram says >=2 mm.
     * Retain raw distance, use the conservative 10 mm threshold for validity.
     */
    return micolink_fresh(s,now) && s->tof_status==1u && s->distance_mm>=10u;
}
bool micolink_flow_valid(const struct micolink_sample *s,uint32_t now)
{
    return micolink_fresh(s,now) && s->flow_status==1u;
}
