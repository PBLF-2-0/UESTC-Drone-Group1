#include "telemetry.h"
static void put(struct text_buffer *b, char ch)
{
    if (b->length+1u<b->capacity) { b->data[b->length++]=ch; b->data[b->length]=0; }
}
void text_append(struct text_buffer *b,const char *s) { while (*s) put(b,*s++); }
void text_u32(struct text_buffer *b,uint32_t v)
{
    char temp[10]; unsigned n=0;
    do { temp[n++]=(char)('0'+v%10u); v/=10u; } while(v);
    while(n) put(b,temp[--n]);
}
void text_i32(struct text_buffer *b,int32_t v)
{
    if (v<0) put(b,'-');
    text_u32(b,v<0 ? 0u-(uint32_t)v : (uint32_t)v);
}
