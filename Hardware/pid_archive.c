#include <stdbool.h>
#include "pid_archive.h"
#include "crc32.h"
#include "pid_trial.h"

#define RECORD_MAGIC UINT32_C(0x31444950)
#define RECORD_POWER_MAGIC UINT32_C(0x32444950)
#define RECORD_COMMITTED UINT32_C(0x4b4f4450)

enum { DATA_OFFSET = W25Q128_PAGE_SIZE, COMMIT_OFFSET = W25Q128_SECTOR_SIZE - sizeof(uint32_t) };
enum { LEGACY_ROW_BYTES = 18, LEGACY_HEADER_BYTES = 32 };
_Static_assert(offsetof(struct pid_record_row, motors) == LEGACY_ROW_BYTES, "PID1 row layout");
_Static_assert(offsetof(struct pid_record_header, collective) == LEGACY_HEADER_BYTES, "PID1 header layout");
_Static_assert(DATA_OFFSET + PID_ARCHIVE_SAMPLES * LEGACY_ROW_BYTES <= COMMIT_OFFSET, "PID1 sector fit");
enum { POWER_SLOT_SIZE = PID_ARCHIVE_POWER_SLOT_SIZE,
       POWER_BASE = PID_ARCHIVE_POWER_BASE,
       GYRO_OFFSET = POWER_SLOT_SIZE - W25Q128_SECTOR_SIZE };
/* GYRO_TRACE_MAGIC_FS500 / _FS2000 (gyro_trace.h): the gyro scale of the samples. */
_Static_assert(sizeof(struct gyro_trace_record) + GYRO_TRACE_SAMPLES * sizeof(int16_t) <= W25Q128_SECTOR_SIZE,
               "Selected-axis FIFO trace fits a single sector");
_Static_assert(DATA_OFFSET + PID_ARCHIVE_POWER_SAMPLES * sizeof(struct pid_record_row) <= POWER_SLOT_SIZE,
               "PID2 slot fit");
#define POWER_MARKER UINT32_C(0x32445250)
/* PID1 (unpowered, 18-byte rows) records are packed through one page-sized
 * buffer instead of a whole-record copy (was 3.6 KB of RAM). The streaming
 * writer collects its current page in the same buffer. */
static uint8_t legacy_page[W25Q128_PAGE_SIZE];

struct slot {
    uint32_t sequence;
    bool erased, owned, committed;
};
static struct slot slots[PID_ARCHIVE_SLOTS];
static uint32_t sequence;
static bool ready;

/* PID1 rows are staged in the first sector of the slot's power area while the
 * run streams and copied behind the header when it is sealed, so the header
 * sector stays blank (free) until the record is written. */
_Static_assert(DATA_OFFSET + PID_ARCHIVE_SAMPLES * LEGACY_ROW_BYTES <= W25Q128_SECTOR_SIZE, "PID1 staging fit");
static struct {
    int index;                    /* reserved slot, -1 for none */
    bool open, powered, owned;    /* owned: the power area held this archive's marker */
    uint32_t base;                /* power area of the slot */
    uint32_t erased_end;          /* power-area offset where the erased sectors end */
    uint32_t flushed, crc;        /* data bytes programmed, running data CRC */
    unsigned fill, rows;          /* bytes in the page buffer, rows appended */
    enum flash_result result;     /* first write error, sticky */
} writer = {.index = -1};
static struct reader_state {
    uint32_t data;                /* address of row 0 */
    unsigned row_bytes, count;
} reader;

/* Table CRC-32 (crc32.h), bit-identical to the former bitwise loop. */
static uint32_t crc_step(uint32_t crc, const void *data, size_t length) { return crc32_step(crc, data, length); }
static uint32_t crc32(const void *data, size_t length) { return ~crc_step(UINT32_MAX, data, length); }

/* Byte k of the packed PID1 stream: the first LEGACY_ROW_BYTES of each row. */
static uint8_t legacy_byte(const struct pid_record_row *rows, size_t k)
{
    return ((const uint8_t *)&rows[k / LEGACY_ROW_BYTES])[k % LEGACY_ROW_BYTES];
}
static uint32_t legacy_crc(const struct pid_record_row *rows, size_t length)
{
    uint32_t crc = UINT32_MAX;
    for (size_t k = 0; k < length; k += LEGACY_ROW_BYTES)
        crc = crc_step(crc, &rows[k / LEGACY_ROW_BYTES], LEGACY_ROW_BYTES);
    return ~crc;
}

static uint32_t address(unsigned index) { return PID_ARCHIVE_BASE + index * W25Q128_SECTOR_SIZE; }

static bool newer(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }

static bool header_valid(const struct pid_record_header *header)
{
    /* v2.7: a powered record may have target 0 (attitude hold); board-only rate
     * trials still require a nonzero step. */
    bool powered = header->magic == RECORD_POWER_MAGIC;
    if (powered && (header->collective < 1u || header->collective > 990u ||
        header->duration_ms < 5000u || header->duration_ms > 60000u ||
        !pid_profile_valid(header->return_profile) || (!header->closed_loop_axes && header->return_profile) ||
        (header->closed_loop_axes && header->closed_loop_axes != 7u &&
         (header->axis >= 3u || header->closed_loop_axes != (1u << header->axis))) ||
        header->power_crc != crc32(header, offsetof(struct pid_record_header, power_crc)))) return false;
    if (powered && (header->return_profile & PID_PROFILE_GUARD_INFO) &&
        (header->stop_info_version!=1u ||
         header->stop_info_crc!=crc32(header,offsetof(struct pid_record_header,stop_info_crc)))) return false;
    return (powered || header->magic == RECORD_MAGIC) && header->sequence &&
        header->count && header->count <= (powered ? PID_ARCHIVE_POWER_SAMPLES : PID_ARCHIVE_SAMPLES) &&
        header->axis < 3u &&
        header->complete <= 1u && (header->target || powered) && header->target >= -300 && header->target <= 300 &&
        header->milli_gain[0] <= 20000u && header->milli_gain[1] <= 20000u && header->milli_gain[2] <= 20000u &&
        header->header_crc == crc32(header, offsetof(struct pid_record_header, header_crc));
}

static enum flash_result check_erased(uint32_t base, bool *erased)
{
    uint8_t page[W25Q128_PAGE_SIZE];
    *erased = false;
    for (uint32_t offset = 0; offset < W25Q128_SECTOR_SIZE; offset += sizeof page) {
        const enum flash_result result = w25q128_read(base + offset, page, sizeof page);
        if (result != FLASH_OK) return result;
        for (size_t i = 0; i < sizeof page; ++i) if (page[i] != 0xffu) return FLASH_OK;
    }
    *erased = true;
    return FLASH_OK;
}

enum flash_result pid_archive_open(void)
{
    ready = false;
    sequence = 0;
    writer.index = -1;
    writer.open = false;
    reader.count = 0;
    for (unsigned i = 0; i < PID_ARCHIVE_SLOTS; ++i) {
        struct pid_record_header header;
        slots[i] = (struct slot){0};
        enum flash_result result = w25q128_read(address(i), &header, sizeof header);
        if (result != FLASH_OK) return result;
        if (header_valid(&header)) {
            uint32_t marker;
            result = w25q128_read(address(i) + COMMIT_OFFSET, &marker, sizeof marker);
            if (result != FLASH_OK) return result;
            slots[i].owned = true;
            slots[i].committed = marker == RECORD_COMMITTED;
            slots[i].sequence = header.sequence;
            if (!sequence || newer(header.sequence, sequence)) sequence = header.sequence;
        } else {
            result = check_erased(address(i), &slots[i].erased);
            if (result != FLASH_OK) return result;
        }
    }
    ready = true;
    return FLASH_OK;
}

static uint32_t power_slot(unsigned index) { return POWER_BASE + index * POWER_SLOT_SIZE; }

/* The power region belongs to this archive alone. A slot whose marker is
 * missing (power lost between erasing sector 0 and writing the marker, or an
 * SPI error there) still holds this archive's older data: erase what is not
 * blank instead of locking the slot, which find_write_slot would pick again
 * after every reboot. With the marker present every sector is erased. */
static enum flash_result erase_power_sector(uint32_t sector, bool owned)
{
    bool erased = false;
    if (!owned) {
        const enum flash_result result = check_erased(sector, &erased);
        if (result != FLASH_OK) return result;
    }
    return erased ? FLASH_OK : w25q128_erase_sector(sector);
}

static enum flash_result prepare_power_slot(unsigned index, size_t length)
{
    const uint32_t base = power_slot(index);
    uint32_t marker;
    enum flash_result result = w25q128_read(base, &marker, sizeof marker);
    if (result != FLASH_OK) return result;
    for (uint32_t offset = 0; offset < DATA_OFFSET + length; offset += W25Q128_SECTOR_SIZE) {
        result = erase_power_sector(base + offset, marker == POWER_MARKER);
        if (result != FLASH_OK) return result;
        if (offset == 0u) {
            const uint32_t owner = POWER_MARKER;
            result = w25q128_program_page(base, &owner, sizeof owner);
            if (result != FLASH_OK) return result;
        }
    }
    return FLASH_OK;
}

static int find_write_slot(void)
{
    int oldest = -1;
    unsigned commits = 0;
    for (unsigned i = 0; i < PID_ARCHIVE_SLOTS; ++i)
        if (slots[i].committed) ++commits;
    for (unsigned i = 0; i < PID_ARCHIVE_SLOTS; ++i) {
        const struct slot *slot = &slots[i];
        if (slot->erased || (slot->owned && !slot->committed)) return (int)i;
        if (slot->committed && (oldest < 0 || newer(slots[oldest].sequence, slot->sequence))) oldest = (int)i;
    }
    return commits > 1 ? oldest : -1;
}

static bool gyro_arguments_valid(const struct pid_record_header *header, size_t length,
    const struct gyro_trace_record *gyro, const int16_t *samples)
{
    return gyro && samples && gyro->axis == header->axis && gyro->hz == GYRO_TRACE_HZ &&
        gyro->count <= GYRO_TRACE_SAMPLES && gyro->state >= GYRO_TRACE_COMPLETE &&
        gyro->state <= GYRO_TRACE_RESTORE && DATA_OFFSET + length <= GYRO_OFFSET;
}

/* Magic, the next sequence and every CRC; false when the header is not storable. */
static bool seal(struct pid_record_header *record, bool powered, uint32_t data_crc)
{
    record->magic = powered ? RECORD_POWER_MAGIC : RECORD_MAGIC;
    if (++sequence == 0) ++sequence;
    record->sequence = sequence;
    record->data_crc = data_crc;
    record->header_crc = crc32(record, offsetof(struct pid_record_header, header_crc));
    if (powered) record->power_crc = crc32(record, offsetof(struct pid_record_header, power_crc));
    if (powered && (record->return_profile & PID_PROFILE_GUARD_INFO))
        record->stop_info_crc=crc32(record,offsetof(struct pid_record_header,stop_info_crc));
    return header_valid(record);
}

static enum flash_result write_gyro(uint32_t data_base, const struct gyro_trace_record *gyro, const int16_t *samples)
{
    struct gyro_trace_record meta = *gyro;
    meta.magic = gyro->magic == GYRO_TRACE_MAGIC_FS500 ? GYRO_TRACE_MAGIC_FS500 : GYRO_TRACE_MAGIC_FS2000;
    meta.data_crc = crc32(samples, meta.count * sizeof *samples);
    meta.header_crc = crc32(&meta, offsetof(struct gyro_trace_record, header_crc));
    const uint32_t gyro_base = data_base + GYRO_OFFSET;
    enum flash_result result = w25q128_program_page(gyro_base, &meta, sizeof meta);
    if (result != FLASH_OK) return result;
    const uint8_t *source = (const uint8_t *)samples;
    const size_t total = meta.count * sizeof *samples;
    for (size_t offset = 0; offset < total;) {
        const uint32_t target = gyro_base + sizeof meta + offset;
        size_t part = W25Q128_PAGE_SIZE - target % W25Q128_PAGE_SIZE;
        if (part > total - offset) part = total - offset;
        result = w25q128_program_page(target, source + offset, part);
        if (result != FLASH_OK) return result;
        offset += part;
    }
    return FLASH_OK;
}

static enum flash_result commit(unsigned index, struct pid_record_header *header, const struct pid_record_header *record)
{
    const uint32_t marker = RECORD_COMMITTED;
    const enum flash_result result = w25q128_program_page(address(index) + COMMIT_OFFSET, &marker, sizeof marker);
    if (result == FLASH_OK) {
        slots[index].committed = true;
        *header = *record;
    }
    return result;
}

enum flash_result pid_archive_save(struct pid_record_header *header, const struct pid_record_row *rows)
{ return pid_archive_save_with_gyro(header, rows, 0, 0); }

enum flash_result pid_archive_save_with_gyro(struct pid_record_header *header, const struct pid_record_row *rows,
    const struct gyro_trace_record *gyro, const int16_t *samples)
{
    if (!ready) return FLASH_NOT_READY;
    if (!header || !rows || !header->count) return FLASH_ARGUMENT;
    const bool powered = header->collective != 0u;
    if (header->count > (powered ? PID_ARCHIVE_POWER_SAMPLES : PID_ARCHIVE_SAMPLES)) return FLASH_ARGUMENT;
    const size_t length = header->count * (powered ? sizeof *rows : LEGACY_ROW_BYTES);
    const bool has_gyro = powered && (header->return_profile & PID_PROFILE_GYRO_TRACE);
    if (has_gyro && !gyro_arguments_valid(header, length, gyro, samples)) return FLASH_ARGUMENT;
    const uint8_t *data = (const uint8_t *)rows;
    struct pid_record_header record = *header;
    if (!seal(&record, powered, powered ? crc32(data, length) : legacy_crc(rows, length))) return FLASH_ARGUMENT;
    const int index = find_write_slot();
    if (index < 0) return FLASH_PROTECTED;
    const bool erased = slots[index].erased;
    slots[index] = (struct slot){0};
    const uint32_t base = address((unsigned)index);
    enum flash_result result = erased ? FLASH_OK : w25q128_erase_sector(base);
    if (result != FLASH_OK) return result;
    result = w25q128_program_page(base, &record, powered ? sizeof record : LEGACY_HEADER_BYTES);
    if (result != FLASH_OK) return result;
    slots[index] = (struct slot){.sequence = record.sequence, .owned = true};
    if (powered) {
        result = prepare_power_slot((unsigned)index, has_gyro ? POWER_SLOT_SIZE - DATA_OFFSET : length);
        if (result != FLASH_OK) return result;
    }
    const uint32_t data_base = powered ? power_slot((unsigned)index) : base;
    for (size_t written = 0; written < length; written += W25Q128_PAGE_SIZE) {
        size_t count = length - written;
        if (count > W25Q128_PAGE_SIZE) count = W25Q128_PAGE_SIZE;
        const uint8_t *page = data + written;
        if (!powered) {
            for (size_t k = 0; k < count; ++k) legacy_page[k] = legacy_byte(rows, written + k);
            page = legacy_page;
        }
        result = w25q128_program_page(data_base + DATA_OFFSET + written, page, count);
        if (result != FLASH_OK) return result;
    }
    if (has_gyro) {
        result = write_gyro(data_base, gyro, samples);
        if (result != FLASH_OK) return result;
    }
    return commit((unsigned)index, header, &record);
}

/* ------------------------------------------------------------ streaming writer */

/* The header sector was never programmed by the stream: the slot is free again. */
static void release(int index)
{
    if (index >= 0) slots[index] = (struct slot){.erased = true};
    writer.index = -1;
    writer.open = false;
}

static enum flash_result erase_next(void);
static enum flash_result take_slot(void);

/* Take the write slot: erase its header sector, mark the power area as this
 * archive's and have its first sectors erased. */
static enum flash_result reserve(unsigned sectors)
{
    if (!ready) return FLASH_NOT_READY;
    if (writer.index < 0) {
        const enum flash_result result = take_slot();
        if (result != FLASH_OK) return result;
    }
    while (writer.erased_end < sectors * W25Q128_SECTOR_SIZE) {
        const enum flash_result result = erase_next();
        if (result != FLASH_OK) return result;
    }
    return FLASH_OK;
}

/* Before a run (pre-erase): two sectors, so its first ~280 PID2 rows need no erase. */
enum flash_result pid_archive_stream_reserve(void) { return reserve(2u); }

static enum flash_result take_slot(void)
{
    const int index = find_write_slot();
    if (index < 0) return FLASH_PROTECTED;
    const bool erased = slots[index].erased;
    /* Neither free nor a record while reserved: nothing else picks it. */
    slots[index] = (struct slot){0};
    enum flash_result result = erased ? FLASH_OK : w25q128_erase_sector(address((unsigned)index));
    if (result != FLASH_OK) return result;
    const uint32_t base = power_slot((unsigned)index);
    uint32_t marker;
    result = w25q128_read(base, &marker, sizeof marker);
    if (result != FLASH_OK) return result;
    const bool owned = marker == POWER_MARKER;
    result = erase_power_sector(base, owned);
    if (result != FLASH_OK) return result;
    const uint32_t owner = POWER_MARKER;
    result = w25q128_program_page(base, &owner, sizeof owner);
    if (result != FLASH_OK) return result;
    writer.index = index;
    writer.open = false;
    writer.owned = owned;
    writer.base = base;
    writer.erased_end = W25Q128_SECTOR_SIZE;
    writer.result = FLASH_OK;
    return FLASH_OK;
}

enum flash_result pid_archive_stream_begin(bool powered)
{
    if (writer.open) return FLASH_IN_USE;
    /* Not reserved in advance: only the sector the first rows need. */
    const enum flash_result result = reserve(1u);
    if (result != FLASH_OK) return result;
    writer.open = true;
    writer.powered = powered;
    writer.flushed = 0;
    writer.fill = writer.rows = 0;
    writer.crc = UINT32_MAX;
    writer.result = FLASH_OK;
    reader.count = 0;
    return FLASH_OK;
}

static enum flash_result erase_next(void)
{
    if (writer.erased_end >= POWER_SLOT_SIZE) return writer.result = FLASH_ARGUMENT;
    const enum flash_result result = erase_power_sector(writer.base + writer.erased_end, writer.owned);
    if (result == FLASH_OK) writer.erased_end += W25Q128_SECTOR_SIZE;
    else writer.result = result;
    return result;
}

/* Program the page buffer at the write position; erase first if a stall left
 * the erase-ahead behind. */
static enum flash_result flush(void)
{
    const uint32_t offset = DATA_OFFSET + writer.flushed;
    enum flash_result result = FLASH_OK;
    while (result == FLASH_OK && offset + writer.fill > writer.erased_end) result = erase_next();
    if (result == FLASH_OK) result = w25q128_program_page(writer.base + offset, legacy_page, writer.fill);
    if (result != FLASH_OK) writer.result = result;
    writer.flushed += writer.fill;
    writer.fill = 0;
    return result;
}

enum flash_result pid_archive_stream_append(const struct pid_record_row *row)
{
    if (!writer.open) return FLASH_NOT_READY;
    if (writer.result != FLASH_OK) return writer.result;
    if (writer.rows >= (writer.powered ? PID_ARCHIVE_POWER_SAMPLES : PID_ARCHIVE_SAMPLES)) return FLASH_ARGUMENT;
    const unsigned bytes = writer.powered ? sizeof *row : LEGACY_ROW_BYTES;
    writer.crc = crc_step(writer.crc, row, bytes);
    const uint8_t *from = (const uint8_t *)row;
    for (unsigned i = 0; i < bytes; ++i) {
        legacy_page[writer.fill++] = from[i];
        if (writer.fill == W25Q128_PAGE_SIZE && flush() != FLASH_OK) return writer.result;
    }
    ++writer.rows;
    return FLASH_OK;
}

enum flash_result pid_archive_stream_prepare(void)
{
    if (!writer.open || writer.result != FLASH_OK) return writer.open ? writer.result : FLASH_NOT_READY;
    /* PID1 staging fits the first sector. PID2: when the write position enters
     * the last erased sector, erase the next one (~146 rows of warning). */
    if (writer.powered && writer.erased_end < POWER_SLOT_SIZE &&
        DATA_OFFSET + writer.flushed + writer.fill + W25Q128_SECTOR_SIZE > writer.erased_end) return erase_next();
    return FLASH_OK;
}

void pid_archive_stream_abort(void)
{
    if (!writer.open) return;
    reader = (struct reader_state){.data = writer.base + DATA_OFFSET,
        .row_bytes = writer.powered ? sizeof(struct pid_record_row) : LEGACY_ROW_BYTES, .count = writer.rows};
    if (writer.fill) (void)flush();
    release(writer.index);
}

enum flash_result pid_archive_stream_finish(struct pid_record_header *header,
    const struct gyro_trace_record *gyro, const int16_t *samples)
{
    if (!writer.open) return FLASH_NOT_READY;
    const int index = writer.index;
    const bool powered = writer.powered;
    const size_t row_bytes = powered ? sizeof(struct pid_record_row) : LEGACY_ROW_BYTES;
    enum flash_result result = writer.result;
    if (result == FLASH_OK && writer.fill) result = flush();
    /* Rows of this run stay readable even when no record is committed. */
    reader = (struct reader_state){.data = writer.base + DATA_OFFSET, .row_bytes = row_bytes, .count = writer.rows};
    const uint32_t staging = writer.base, data_crc = ~writer.crc, erased_end = writer.erased_end;
    const bool owned = writer.owned;
    const unsigned rows = writer.rows;
    if (result != FLASH_OK || !ready) { release(index); return result != FLASH_OK ? result : FLASH_NOT_READY; }
    /* Same argument checks, in the same order, as pid_archive_save_with_gyro. */
    if (!header || !header->count || header->count != rows || (header->collective != 0u) != powered) {
        release(index);
        return FLASH_ARGUMENT;
    }
    const size_t length = rows * row_bytes;
    const bool has_gyro = powered && (header->return_profile & PID_PROFILE_GYRO_TRACE);
    if (has_gyro && !gyro_arguments_valid(header, length, gyro, samples)) { release(index); return FLASH_ARGUMENT; }
    struct pid_record_header record = *header;
    if (!seal(&record, powered, data_crc)) { release(index); return FLASH_ARGUMENT; }
    if (has_gyro && erased_end <= GYRO_OFFSET) {
        result = erase_power_sector(staging + GYRO_OFFSET, owned);
        if (result != FLASH_OK) { release(index); return result; }
    }
    /* From here the header sector is written: an unfinished record is owned
     * but uncommitted, which find_write_slot reuses (as in the whole-array save). */
    writer.index = -1;
    writer.open = false;
    const uint32_t base = address((unsigned)index);
    result = w25q128_program_page(base, &record, powered ? sizeof record : LEGACY_HEADER_BYTES);
    if (result != FLASH_OK) return result;
    slots[index] = (struct slot){.sequence = record.sequence, .owned = true};
    for (size_t done = 0; !powered && done < length; done += W25Q128_PAGE_SIZE) {
        size_t count = length - done;
        if (count > W25Q128_PAGE_SIZE) count = W25Q128_PAGE_SIZE;
        result = w25q128_read(staging + DATA_OFFSET + done, legacy_page, count);
        if (result == FLASH_OK) result = w25q128_program_page(base + DATA_OFFSET + done, legacy_page, count);
        if (result != FLASH_OK) return result;
    }
    if (has_gyro) {
        result = write_gyro(staging, gyro, samples);
        if (result != FLASH_OK) return result;
    }
    result = commit((unsigned)index, header, &record);
    if (result == FLASH_OK && !powered) {
        /* The record now holds its own copy; leave the power area as the
         * whole-array save would (a failed erase costs nothing). */
        reader.data = base + DATA_OFFSET;
        (void)w25q128_erase_sector(staging);
    }
    return result;
}

/* ------------------------------------------------------------ streaming reader */

enum flash_result pid_archive_stream_open(unsigned recent, struct pid_record_header *header,
    struct gyro_trace_record *gyro, int16_t *samples)
{
    if (!ready) return FLASH_NOT_READY;
    if (!header || recent >= PID_ARCHIVE_SLOTS) return FLASH_ARGUMENT;
    reader.count = 0;
    int index = -1;
    for (unsigned offset = 0; offset <= recent; ++offset) {
        int best = -1;
        for (unsigned i = 0; i < PID_ARCHIVE_SLOTS; ++i) {
            if (!slots[i].committed || (index >= 0 && !newer(slots[index].sequence, slots[i].sequence))) continue;
            if (best < 0 || newer(slots[i].sequence, slots[best].sequence)) best = (int)i;
        }
        if (best < 0) return FLASH_NOT_READY;
        index = best;
    }
    const uint32_t base = address((unsigned)index);
    enum flash_result result = w25q128_read(base, header, sizeof *header);
    if (result != FLASH_OK) return result;
    if (!header_valid(header) || header->sequence != slots[index].sequence) return FLASH_VERIFY;
    const bool powered = header->magic == RECORD_POWER_MAGIC;
    const size_t row_bytes = powered ? sizeof(struct pid_record_row) : LEGACY_ROW_BYTES;
    const size_t length = header->count * row_bytes;
    const uint32_t data_base = powered ? power_slot((unsigned)index) : base;
    /* The data CRC is checked in chunks; no copy of the record is kept. */
    uint32_t crc = UINT32_MAX;
    for (size_t done = 0; done < length;) {
        uint8_t chunk[64];
        size_t count = length - done;
        if (count > sizeof chunk) count = sizeof chunk;
        result = w25q128_read(data_base + DATA_OFFSET + done, chunk, count);
        if (result != FLASH_OK) return result;
        crc = crc_step(crc, chunk, count);
        done += count;
    }
    if (header->data_crc != ~crc) return FLASH_VERIFY;
    if (gyro) *gyro = (struct gyro_trace_record){0};
    if (powered && (header->return_profile & PID_PROFILE_GYRO_TRACE) && gyro && samples) {
        if (DATA_OFFSET + length > GYRO_OFFSET) return FLASH_VERIFY;
        result = w25q128_read(data_base + GYRO_OFFSET, gyro, sizeof *gyro);
        if (result != FLASH_OK) return result;
        if ((gyro->magic != GYRO_TRACE_MAGIC_FS500 && gyro->magic != GYRO_TRACE_MAGIC_FS2000) || gyro->axis != header->axis || gyro->count > GYRO_TRACE_SAMPLES ||
            gyro->hz != GYRO_TRACE_HZ || (gyro->bandwidth_hz != 42u && gyro->bandwidth_hz != 256u) || gyro->state < GYRO_TRACE_COMPLETE ||
            gyro->state > GYRO_TRACE_RESTORE ||
            gyro->header_crc != crc32(gyro, offsetof(struct gyro_trace_record, header_crc))) return FLASH_VERIFY;
        result = gyro->count ? w25q128_read(data_base + GYRO_OFFSET + sizeof *gyro, samples, gyro->count * sizeof *samples) : FLASH_OK;
        if (result != FLASH_OK) return result;
        if (gyro->data_crc != crc32(samples, gyro->count * sizeof *samples)) return FLASH_VERIFY;
    }
    if (!powered) header->collective = 0;
    reader = (struct reader_state){.data = data_base + DATA_OFFSET, .row_bytes = row_bytes, .count = header->count};
    return FLASH_OK;
}

enum flash_result pid_archive_stream_rows(unsigned first, unsigned count, struct pid_record_row *rows)
{
    if (!rows || first > reader.count || count > reader.count - first) return FLASH_ARGUMENT;
    if (reader.row_bytes == sizeof *rows)
        return count ? w25q128_read(reader.data + first * sizeof *rows, rows, count * sizeof *rows) : FLASH_OK;
    for (unsigned i = 0; i < count; ++i) {
        rows[i] = (struct pid_record_row){0};
        const enum flash_result result = w25q128_read(reader.data + (first + i) * LEGACY_ROW_BYTES, &rows[i], LEGACY_ROW_BYTES);
        if (result != FLASH_OK) return result;
    }
    return FLASH_OK;
}

enum flash_result pid_archive_read(unsigned recent, struct pid_record_header *header, struct pid_record_row *rows)
{ return pid_archive_read_with_gyro(recent, header, rows, 0, 0); }

enum flash_result pid_archive_read_with_gyro(unsigned recent, struct pid_record_header *header,
    struct pid_record_row *rows, struct gyro_trace_record *gyro, int16_t *samples)
{
    if (!ready) return FLASH_NOT_READY;
    if (!rows) return FLASH_ARGUMENT;
    const enum flash_result result = pid_archive_stream_open(recent, header, gyro, samples);
    return result == FLASH_OK ? pid_archive_stream_rows(0, header->count, rows) : result;
}
