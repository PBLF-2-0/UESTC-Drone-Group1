#ifndef GYRO_TRACE_H
#define GYRO_TRACE_H
#include <stdbool.h>
#include <stdint.h>

enum { GYRO_TRACE_SAMPLES = 2000u, GYRO_TRACE_HZ = 1000u };
enum gyro_trace_state { GYRO_TRACE_OFF, GYRO_TRACE_WAIT, GYRO_TRACE_ACTIVE,
    GYRO_TRACE_COMPLETE, GYRO_TRACE_STOPPED, GYRO_TRACE_IO, GYRO_TRACE_OVERFLOW,
    GYRO_TRACE_CONFIG, GYRO_TRACE_TIMEOUT, GYRO_TRACE_RESTORE };
/* Samples are unscaled sensor counts, from the selected hardware FIFO source.
 * The default retains 42 Hz DLPF. Explicit wideband uses 256 Hz / 1 kHz.
 * No upsampling is performed. Restore and verify original settings at exit. */
struct gyro_trace_record {
    uint32_t magic, start_ms, span_us, data_crc;
    uint16_t count, hz, bandwidth_hz;
    uint8_t axis, state;
    uint32_t header_crc;
};
extern struct gyro_trace_record g_gyro_trace_record;
extern int16_t g_gyro_trace_samples[GYRO_TRACE_SAMPLES];
/* The magic encodes the gyro full scale of the samples (gy86.h):
 * FS500 (+-500 deg/s, 65.5 LSB per deg/s) or FS2000 (+-2000 deg/s, 16.4). */
enum { GYRO_TRACE_MAGIC_FS500 = 0x31525947u /* "GYR1" */, GYRO_TRACE_MAGIC_FS2000 = 0x32525947u /* "GYR2" */ };
static inline uint8_t gyro_trace_fs_sel(const struct gyro_trace_record *r)
{ return r->magic == GYRO_TRACE_MAGIC_FS500 ? 1u : 3u; }
void gyro_trace_request(unsigned axis, uint32_t start_at_ms, bool wideband);
void gyro_trace_cancel(void);
/* Sensor-task ownership of I2C is preserved. Returns whether 1 kHz FIFO is active. */
bool gyro_trace_service(uint32_t now_ms, uint32_t cycles);
bool gyro_trace_busy(void);
bool gyro_trace_restore_failed(void);
#endif
