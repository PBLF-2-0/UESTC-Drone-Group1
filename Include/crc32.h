#ifndef CRC32_H
#define CRC32_H
#include <stddef.h>
#include <stdint.h>
/* Reflected CRC-32 (IEEE 802.3, polynomial 0xEDB88320), matching the
 * bit-by-bit implementation for stored Flash records (board settings, flight
 * recorder, PID archive). Table driven: one 1 KB table in Flash, about 8 cycles
 * per byte. crc32_step continues a running value (start UINT32_MAX, finish
 * with ~); crc32_bytes is the whole computation. */
uint32_t crc32_step(uint32_t crc, const void *data, size_t length);
static inline uint32_t crc32_bytes(const void *data, size_t length) { return ~crc32_step(UINT32_MAX, data, length); }
#endif
