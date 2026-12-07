/* Independent implementation of native MSP v2 framing and sensor payloads.
 * Payload reference: iNavFlight/inav src/main/msp/msp_protocol_v2_sensor_msg.h.
 * CRC8 DVB-S2 covers flags, command, length and payload (polynomial 0xD5).
 */
#include "mtf02_msp.h"
#include <limits.h>
static int32_t signed_le(const uint8_t *b)
{
    uint32_t v=(uint32_t)b[0]|((uint32_t)b[1]<<8)|((uint32_t)b[2]<<16)|((uint32_t)b[3]<<24);
    return v<=INT32_MAX ? (int32_t)v : -1-(int32_t)(UINT32_MAX-v);
}
static void discard(struct mtf02_msp_parser *p, unsigned n)
{
    p->used-=n;
    for (unsigned i=0;i<p->used;++i) p->bytes[i]=p->bytes[i+n];
}
void mtf02_msp_init(struct mtf02_msp_parser *p) { *p=(struct mtf02_msp_parser){0}; }
void mtf02_msp_expire(struct mtf02_msp_parser *p,uint32_t now)
{
    if (p->used && (uint32_t)(now-p->last_ms)>=100u) {
        p->used=0; ++p->stats.timeouts;
    }
}
bool mtf02_msp_feed(struct mtf02_msp_parser *p,uint8_t byte,uint32_t now)
{
    bool updated=false;
    mtf02_msp_expire(p,now); p->last_ms=now;
    p->bytes[p->used++]=byte;
    while (p->used) {
        if (p->bytes[0]!='$') { discard(p,1); continue; }
        if (p->used<3u) break;
        if (p->bytes[1]!='X' || p->bytes[2]!='<') { discard(p,1); continue; }
        if (p->used<8u) break;
        unsigned len=p->bytes[6]|((unsigned)p->bytes[7]<<8);
        if (len>64u) { ++p->stats.length_errors; discard(p,1); continue; }
        unsigned total=len+9u;
        if (p->used<total) break;
        uint8_t crc=0;
        for (unsigned i=3;i<total-1u;++i) {
            crc^=p->bytes[i];
            for (unsigned bit=0;bit<8u;++bit)
                crc=(uint8_t)((crc<<1)^((crc&128u)?0xd5u:0u));
        }
        if (crc!=p->bytes[total-1u]) { ++p->stats.crc_errors; discard(p,1); continue; }
        ++p->stats.frames;
        unsigned cmd=p->bytes[4]|((unsigned)p->bytes[5]<<8);
        if (p->bytes[3]!=0u) ++p->stats.ignored_frames;
        else if (cmd==0x1f01u && len==5u) {
            p->sample.range_quality=p->bytes[8];
            p->sample.distance_mm=signed_le(p->bytes+9);
            p->sample.range_ms=now; ++p->sample.range_samples; updated=true;
        } else if (cmd==0x1f02u && len==9u) {
            p->sample.flow_quality=p->bytes[8];
            p->sample.motion_x=signed_le(p->bytes+9);
            p->sample.motion_y=signed_le(p->bytes+13);
            p->sample.flow_ms=now; ++p->sample.flow_samples; updated=true;
        } else if (cmd==0x1f01u || cmd==0x1f02u) ++p->stats.length_errors;
        else ++p->stats.ignored_frames;
        discard(p,total);
    }
    return updated;
}
bool mtf02_msp_range_valid(const struct mtf02_msp_sample *s,uint32_t now)
{
    return s->range_samples && (uint32_t)(now-s->range_ms)<200u &&
           s->distance_mm>=10 && s->range_quality>0u;
}
bool mtf02_msp_flow_valid(const struct mtf02_msp_sample *s,uint32_t now)
{
    /* Quality is reported separately. Nonzero is only a minimal data gate,
     * not a guarantee of usable navigation accuracy. */
    return s->flow_samples && (uint32_t)(now-s->flow_ms)<200u && s->flow_quality>0u;
}
