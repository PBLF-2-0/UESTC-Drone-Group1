#ifndef TELEMETRY_H
#define TELEMETRY_H
#include <stddef.h>
#include <stdint.h>
struct text_buffer { char *data; size_t capacity, length; };
void text_append(struct text_buffer *, const char *);
void text_i32(struct text_buffer *, int32_t);
void text_u32(struct text_buffer *, uint32_t);
#endif
