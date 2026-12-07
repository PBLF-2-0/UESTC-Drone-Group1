#ifndef PID_ARCHIVE_H
#define PID_ARCHIVE_H

#include "flash_log.h"
#include "gyro_trace.h"

enum {
    PID_ARCHIVE_SLOTS = 16u,
    PID_ARCHIVE_BASE = FLASH_LOG_BASE - PID_ARCHIVE_SLOTS * W25Q128_SECTOR_SIZE,
    PID_ARCHIVE_SAMPLES = 201u,
    PID_ARCHIVE_POWER_SAMPLES = 2001u,
    /* Powered runs (and their 1 kHz FIFO sector) sit below the legacy slots. */
    PID_ARCHIVE_POWER_SLOT_SIZE = 14u * W25Q128_SECTOR_SIZE,
    PID_ARCHIVE_POWER_BASE = PID_ARCHIVE_BASE - PID_ARCHIVE_SLOTS * PID_ARCHIVE_POWER_SLOT_SIZE
};

/* PID2 rows from older firmware used 0/1 with no indication of the cause. */
enum { PID_LIMIT_ANY = 1u, PID_LIMIT_SELECTED = 2u, PID_LIMIT_MIXER = 4u };

struct pid_record_row {
    uint16_t ms;
    int16_t rate, other_rate[2], output, p, i, d;
    uint16_t limited;
    uint8_t motors[6]; /* Four packed 11-bit commands submitted to the ESCs. */
    int16_t angle, desired; /* Relative angle and actual setpoint, in tenths. */
};

struct pid_record_header {
    uint32_t magic, sequence, started_ms, data_crc;
    uint16_t milli_gain[3];
    int16_t target;
    uint16_t count;
    uint8_t axis, complete;
    uint32_t header_crc;
    uint16_t collective, vin_mv, duration_ms;
    uint16_t all_gains[9];
    uint8_t stop_reason, closed_loop_axes; /* Zero on historical three-axis runs. */
    uint16_t return_profile; /* 0: direct recenter, 1: brake then blend. */
    uint32_t power_crc;
    uint32_t stop_power_age_ms, stop_dshot_errors;
    uint16_t stop_power_flags, stop_vin_mv, stop_rotation_cos_q15, stop_info_version;
    uint32_t stop_info_crc;
};

/* Accessed exclusively by the board Flash task. Index zero is the newest commit. */
enum flash_result pid_archive_open(void);
enum flash_result pid_archive_save(struct pid_record_header *header, const struct pid_record_row *rows);
enum flash_result pid_archive_read(unsigned recent, struct pid_record_header *header, struct pid_record_row *rows);
enum flash_result pid_archive_save_with_gyro(struct pid_record_header *header, const struct pid_record_row *rows,
    const struct gyro_trace_record *gyro, const int16_t *samples);
enum flash_result pid_archive_read_with_gyro(unsigned recent, struct pid_record_header *header,
    struct pid_record_row *rows, struct gyro_trace_record *gyro, int16_t *samples);

/* Streaming writer: the same PID1/PID2 records as pid_archive_save_with_gyro,
 * written row by row while a run is captured. Flash task only, and never
 * interleaved with pid_archive_save_with_gyro (they share a page buffer).
 *   reserve: take the write slot early (pre-erase): erase its header sector
 *            and the first two power-area sectors (PID2 data, or the PID1
 *            staging area in the first one);
 *   begin:   start a record in the reserved slot (reserves it, with one
 *            power-area sector, if needed);
 *   append:  one row; full pages are programmed as they fill;
 *   prepare: erase-ahead, keeps one erased sector beyond the write position;
 *   finish:  header, gyro sector and commit marker, as the whole-array save;
 *   abort:   give the slot back without a record.
 * Until the marker is programmed no committed record exists, so a power loss
 * mid-run leaves the older records as they were. */
enum flash_result pid_archive_stream_reserve(void);
enum flash_result pid_archive_stream_begin(bool powered);
enum flash_result pid_archive_stream_append(const struct pid_record_row *row);
enum flash_result pid_archive_stream_prepare(void);
enum flash_result pid_archive_stream_finish(struct pid_record_header *header,
    const struct gyro_trace_record *gyro, const int16_t *samples);
void pid_archive_stream_abort(void);
/* Streaming reader: open validates the record (data CRC read in chunks) and
 * loads the gyro trace like pid_archive_read_with_gyro; rows then reads rows
 * of that record (PID1 rows unpacked, zero beyond byte 18). After finish, or
 * abort with rows written, rows reads the run just streamed. */
enum flash_result pid_archive_stream_open(unsigned recent, struct pid_record_header *header,
    struct gyro_trace_record *gyro, int16_t *samples);
enum flash_result pid_archive_stream_rows(unsigned first, unsigned count, struct pid_record_row *rows);

#endif
