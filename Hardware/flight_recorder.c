#include "flight_recorder.h"
#include "remote_bench.h"
#include "serial.h"
#include "ucos_ii.h"
#include <stddef.h>
#include "crc32.h"

enum {
    PAGE = W25Q128_PAGE_SIZE, SECTOR = W25Q128_SECTOR_SIZE, D = FLIGHT_REC_DATA_SECTORS,
    SROWS = FLIGHT_REC_SECTOR_ROWS, ROW = FLIGHT_REC_ROW, SLOTS_PER_SECTOR = SECTOR / PAGE,
    LEGACY_SECTORS = FLIGHT_REC_LEGACY_SLOT / SECTOR,
    RING_BYTES = FLIGHT_REC_RING_ROWS * FLIGHT_REC_ROW,
    ENTRY_READ = 168u,                 /* header, summary and marks of a directory page */
    HEADER_BYTES = 128u, SUMMARY = 128u,
    HEADER_CHUNKS = (PAGE + ROW - 1u) / ROW,
    /* Rows moved per Flash task pass: two sectors, so a catch-up after a long
     * stall leaves the lower tasks (Bluetooth, OLED) a turn between passes. */
    DRAIN_ROWS_PER_PASS = 2u * FLIGHT_REC_SECTOR_ROWS,
    EXPORT_FRAMES_PER_PASS = 8u, EXPORT_READS_PER_PASS = 64u, EXPORT_STALL_MS = 5000u,
    ROW_HZ = 50u, AUX_EVERY = 5u, MARK_QUEUE = 4u, NO_BLOCK = 0u
};
enum rec_state { REC_IDLE, REC_STARTING, REC_RECORDING, REC_ENDING };
enum scan_state { SCAN_PENDING, SCAN_READY, SCAN_ABSENT };

/* One listed run (newest first). For an old slot, slot holds its index. */
struct entry {
    uint32_t sequence, started_ms, start, rows, duration_ms, first_row;
    uint16_t dropped, slot;
    uint8_t mode, preview, end_reason, exported, overwritten, format;
    int8_t complete;
};

/* Shared between the motor task and the Flash task, critical sections only. */
static struct {
    uint8_t ring[RING_BYTES];
    unsigned head, count, peak;
    uint32_t dropped, started_ms, ended_ms;
    uint32_t produced;           /* rows offered by the motor task (kept + dropped) */
    uint32_t gap_rows;           /* rows lost since the last kept row */
    uint16_t gap_first, gap_last; /* their ms (low 16 bits) */
    struct flight_rec_start start;
    enum rec_state state;
    uint8_t end_reason;
    bool claim;                  /* a run is still to be given its space */
    /* export request */
    struct entry export_entry;
    uint32_t export_first;
    uint16_t export_mask;
    bool export_pending, exporting, export_cancel;
    /* export-confirm / discard requests */
    struct { uint32_t sequence; bool discard; } marks[MARK_QUEUE];
    unsigned mark_count;
    unsigned minutes;
    /* published by the Flash task */
    enum scan_state scan;
    uint32_t block_seq, block_bytes, next_seq, need, unexported;
    struct entry list[FLIGHT_REC_LIST];
    unsigned list_count;
} shared; /* zero-initialised (.bss): minutes 0 reads as the default 15 */

/* Planned minutes of the next run; caller holds the critical section or owns shared. */
static unsigned plan_minutes(void) { return shared.minutes ? shared.minutes : 15u; }

/* Flash task only. */
struct legacy {
    uint32_t sequence, started_ms, rows, duration_ms, dropped, used;
    uint8_t mode, preview, end_reason, exported;
    bool marked, valid;
    int8_t complete;
};
static struct legacy legacy[FLIGHT_REC_LEGACY_SLOTS];
static bool dirty = true;        /* the space check and the list must be redone */
static unsigned planned_minutes;
static uint32_t newest_seq, head_abs, oldest_live;
struct run_state {
    uint32_t sequence, start, cap, sectors, rows, overflow, entry, victim_seq;
    uint32_t victim_start, victim_end;
    bool victim_valid, victim_unexported, victim_marked, victim_noted;
    unsigned legacy_checked;
};
static struct run_state run;
/* Recording statistics of the run being written (summary 148..155). */
static struct { uint32_t last_drain_ms, max_gap_ms, max_erase_ms; } stats;
static uint8_t page[PAGE];
static uint32_t page_addr;
static unsigned page_lo, page_hi;
static bool page_dirty;
static struct {
    bool active, legacy;
    struct entry e;
    unsigned chunk;
    uint32_t row, first, sent, crc, progress_ms, checked;
    uint16_t mask;
    uint8_t status;
} ex;

/* Table CRC-32 (crc32.h), bit-identical to the former bitwise loop. */
static uint32_t crc_step(uint32_t crc, const uint8_t *bytes, size_t length) { return crc32_step(crc, bytes, length); }
static uint32_t crc32(const uint8_t *bytes, size_t length) { return crc32_bytes(bytes, length); }
static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }
static uint32_t get16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
static uint32_t get32(const uint8_t *p) { return get16(p) | get16(p + 2) << 16; }
static uint32_t dir_addr(uint32_t sequence) { return FLIGHT_REC_DIR_BASE + (sequence % FLIGHT_REC_DIR_SLOTS) * PAGE; }
static uint32_t sector_addr(uint32_t abs) { return (abs % D) * SECTOR; }
static uint32_t legacy_base(unsigned slot) { return slot * FLIGHT_REC_LEGACY_SLOT; }
static uint16_t cap16(uint32_t v) { return (uint16_t)(v < 0xffffu ? v : 0xffffu); }

uint32_t flight_rec_sectors_for(unsigned minutes)
{
    /* Rows of the run in whole sectors, plus the sector erased ahead and one spare. */
    const uint32_t rows = (uint32_t)minutes * 60u * FLIGHT_REC_ROW_HZ;
    const uint32_t sectors = (rows + SROWS - 1u) / SROWS + 2u;
    return sectors < D - 1u ? sectors : D - 1u;
}

/* ---------------------------------------------------------------- motor task */

bool flight_rec_begin(const struct flight_rec_start *start, uint32_t now)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    /* A preview never overwrites an unexported record: it runs unrecorded. */
    const bool ok = shared.state == REC_IDLE && shared.scan == SCAN_READY &&
                    !(start->preview && shared.block_seq != NO_BLOCK);
    if (ok) {
        shared.start = *start;
        shared.started_ms = now;
        shared.head = shared.count = shared.peak = 0;
        shared.dropped = shared.produced = shared.gap_rows = 0;
        shared.export_pending = false; /* a flight always wins over a download */
        shared.state = REC_STARTING;
        shared.claim = true;
    }
    OS_EXIT_CRITICAL();
    return ok;
}

/* Caller holds the critical section and has checked the room. */
static void ring_push(const uint8_t row[FLIGHT_REC_ROW])
{
    uint8_t *to = shared.ring + ((shared.head + shared.count) % FLIGHT_REC_RING_ROWS) * ROW;
    for (unsigned i = 0; i < ROW; ++i) to[i] = row[i];
    if (++shared.count > shared.peak) shared.peak = shared.count;
}

void flight_rec_row(const uint8_t row[FLIGHT_REC_ROW])
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    if (shared.state == REC_STARTING || shared.state == REC_RECORDING) {
        ++shared.produced;
        /* After a loss the gap marker goes in first, so a row is kept only
         * when the marker fits too: a hole is never silent. */
        const unsigned need = shared.gap_rows ? 2u : 1u;
        if (FLIGHT_REC_RING_ROWS - shared.count < need) {
            const uint16_t t = (uint16_t)(row[2] | row[3] << 8);
            if (!shared.gap_rows) shared.gap_first = t;
            shared.gap_last = t;
            ++shared.gap_rows; ++shared.dropped;
        } else {
            if (shared.gap_rows) {
                uint8_t gap[FLIGHT_REC_ROW] = {FLIGHT_REC_ROW_GAP};
                put16(gap + 2, shared.gap_last);
                put32(gap + 4, shared.gap_rows); put32(gap + 8, shared.dropped);
                put16(gap + 12, shared.gap_first);
                ring_push(gap);
                shared.gap_rows = 0;
            }
            ring_push(row);
        }
    }
    OS_EXIT_CRITICAL();
}

void flight_rec_end(uint8_t end_reason, uint32_t now)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    if (shared.state == REC_STARTING || shared.state == REC_RECORDING) {
        shared.end_reason = end_reason;
        shared.ended_ms = now;
        shared.state = REC_ENDING;
    }
    OS_EXIT_CRITICAL();
}

bool flight_rec_recording(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const bool busy = shared.state != REC_IDLE;
    OS_EXIT_CRITICAL();
    return busy;
}

void flight_rec_plan(unsigned minutes)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    shared.minutes = minutes;
    OS_EXIT_CRITICAL();
}

bool flight_rec_space(uint32_t *sequence, uint32_t *bytes)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const enum scan_state scan = shared.scan;
    *sequence = scan == SCAN_READY ? shared.block_seq : 0u;
    *bytes = scan == SCAN_READY ? shared.block_bytes : 0u;
    OS_EXIT_CRITICAL();
    return scan == SCAN_ABSENT || (scan == SCAN_READY && *sequence == NO_BLOCK);
}

static uint32_t surviving_bytes(const struct entry *e)
{
    return e->rows > e->first_row ? (e->rows - e->first_row) * ROW : 0u;
}

bool flight_rec_info(unsigned k, int32_t out[FLIGHT_REC_INFO_VALUES])
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const bool found = k >= 1u && k <= shared.list_count;
    if (found) {
        const struct entry *e = &shared.list[k - 1u];
        out[0] = (int32_t)k; out[1] = (int32_t)e->sequence; out[2] = (int32_t)e->started_ms;
        out[3] = e->mode; out[4] = e->preview; out[5] = (int32_t)e->rows; out[6] = (int32_t)e->duration_ms;
        out[7] = e->end_reason; out[8] = e->dropped; out[9] = e->complete;
        out[10] = e->exported; out[11] = e->overwritten; out[12] = (int32_t)surviving_bytes(e);
        out[13] = e->format; out[14] = (int32_t)e->first_row;
    }
    OS_EXIT_CRITICAL();
    return found;
}

void flight_rec_summary(int32_t out[FLIGHT_REC_SUMMARY_VALUES])
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    out[0] = 0; out[1] = (int32_t)shared.list_count; out[2] = (int32_t)shared.unexported;
    out[3] = (int32_t)shared.block_seq; out[4] = (int32_t)shared.block_bytes;
    out[5] = (int32_t)(flight_rec_sectors_for(plan_minutes()) * SECTOR);
    out[6] = (int32_t)(D * SECTOR); out[7] = (int32_t)(FLIGHT_REC_ROW_HZ * ROW);
    out[8] = (int32_t)shared.next_seq; out[9] = (int32_t)plan_minutes();
    out[10] = shared.state != REC_IDLE; out[11] = shared.export_pending || shared.exporting;
    out[12] = shared.scan == SCAN_READY ? 1 : shared.scan == SCAN_ABSENT ? 2 : 0;
    OS_EXIT_CRITICAL();
}

uint32_t flight_rec_export(unsigned k, uint32_t first, uint16_t mask)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    uint32_t sequence = 0;
    if (k >= 1u && k <= shared.list_count && shared.state == REC_IDLE && !shared.export_pending &&
        !shared.exporting && surviving_bytes(&shared.list[k - 1u])) {
        shared.export_entry = shared.list[k - 1u];
        shared.export_first = first;
        shared.export_mask = mask;
        shared.export_pending = true;
        sequence = shared.export_entry.sequence;
    }
    OS_EXIT_CRITICAL();
    return sequence;
}

bool flight_rec_mark(uint32_t sequence, bool discard)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    /* Any run older than the next one: also a record beyond the listed ones. */
    const bool ok = shared.scan == SCAN_READY && sequence && (int32_t)(sequence - shared.next_seq) < 0 &&
                    shared.mark_count < MARK_QUEUE;
    if (ok) {
        shared.marks[shared.mark_count].sequence = sequence;
        shared.marks[shared.mark_count].discard = discard;
        ++shared.mark_count;
    }
    OS_EXIT_CRITICAL();
    return ok;
}

bool flight_rec_export_cancel(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const bool any = shared.export_pending || shared.exporting;
    shared.export_pending = false;
    if (shared.exporting) shared.export_cancel = true;
    OS_EXIT_CRITICAL();
    return any;
}

/* ---------------------------------------------------------------- Flash task */

/* A page program never crosses a page boundary: split at each one. */
static enum flash_result program(uint32_t address, const uint8_t *data, unsigned length)
{
    while (length) {
        unsigned part = PAGE - address % PAGE;
        if (part > length) part = length;
        const enum flash_result result = w25q128_program_page(address, data, part);
        if (result != FLASH_OK) return result;
        address += part; data += part; length -= part;
    }
    return FLASH_OK;
}

static void program_byte(uint32_t address, uint8_t value) { (void)program(address, &value, 1u); }

/* Record rows: the sector is erased and tagged, so no pre-read or read-back. */
static enum flash_result program_rows(uint32_t address, const uint8_t *data, unsigned length)
{
    return w25q128_program_page_unverified(address, data, length);
}

static bool blank(uint32_t address, unsigned length)
{
    uint8_t b[32];
    while (length) {
        const unsigned n = length < sizeof b ? length : sizeof b;
        if (w25q128_read(address, b, n) != FLASH_OK) return false;
        for (unsigned i = 0; i < n; ++i) if (b[i] != 0xffu) return false;
        address += n; length -= n;
    }
    return true;
}

static bool tag_matches(uint32_t abs, uint32_t sequence, uint32_t index)
{
    uint8_t tag[FLIGHT_REC_TAG];
    if (w25q128_read(sector_addr(abs), tag, sizeof tag) != FLASH_OK) return false;
    return get16(tag) == FLIGHT_REC_TAG_MAGIC && get16(tag + 2) == (index & 0xffffu) && get32(tag + 4) == sequence;
}

static uint8_t row_type(uint32_t address)
{
    uint8_t type = 0xffu;
    if (w25q128_read(address, &type, 1u) != FLASH_OK) return 0xffu;
    return type;
}

/* First erased row among n rows from base (rows are contiguous). */
static uint32_t first_erased(uint32_t base, uint32_t n)
{
    uint32_t low = 0, high = n;
    while (low < high) {
        const uint32_t mid = low + (high - low) / 2u;
        if (row_type(base + mid * ROW) != 0xffu) low = mid + 1u; else high = mid;
    }
    return low;
}

/* A run cut short: its tagged sectors and the rows before the first erased one. */
static void measure(uint32_t sequence, uint32_t start, uint32_t limit, uint32_t *sectors, uint32_t *rows)
{
    uint32_t k = 0;
    while (k < limit && tag_matches(start + k, sequence, k)) ++k;
    *sectors = k;
    *rows = 0;
    while (k--) {
        const uint32_t base = sector_addr(start + k) + FLIGHT_REC_TAG;
        if (row_type(base) == 0xffu) continue;
        *rows = k * SROWS + first_erased(base, SROWS);
        break;
    }
}

/* Directory page of a run: header (CRC checked), summary and marks. */
struct dir_entry {
    uint8_t b[ENTRY_READ];
    uint32_t sequence, start;
    bool summary;
};
static bool read_dir(uint32_t sequence, struct dir_entry *d)
{
    const uint32_t address = dir_addr(sequence);
    if (!sequence || w25q128_read(address, d->b, 8u) != FLASH_OK || get32(d->b) != FLIGHT_REC_MAGIC ||
        get32(d->b + 4) != sequence) return false;
    if (w25q128_read(address, d->b, ENTRY_READ) != FLASH_OK ||
        get32(d->b + 124) != crc32(d->b, 124u)) return false;
    d->sequence = sequence;
    d->start = get32(d->b + 52);
    const uint8_t *s = d->b + SUMMARY;
    d->summary = get32(s) == FLIGHT_REC_END_MAGIC && get32(s + 28) == crc32(s, 28u);
    return true;
}
static bool unexported(const uint8_t *marks_page)
{
    return marks_page[FLIGHT_REC_MARK_EXPORTED] == 0xffu && marks_page[FLIGHT_REC_MARK_DISCARDED] == 0xffu;
}
static uint8_t export_state(const uint8_t *marks_page)
{
    return marks_page[FLIGHT_REC_MARK_DISCARDED] == 0u ? 2u : marks_page[FLIGHT_REC_MARK_EXPORTED] == 0u ? 1u : 0u;
}

/* Sectors and rows of a directory run. next_start: start of the next run
 * when known (0 none), bounds a run cut short that is not the newest. */
static void extent(const struct dir_entry *d, uint32_t next_start, uint32_t *sectors, uint32_t *rows)
{
    if (d->summary) {
        *sectors = get16(d->b + SUMMARY + 18);
        *rows = get32(d->b + SUMMARY + 4);
        return;
    }
    const uint32_t limit = next_start > d->start && next_start - d->start < D ? next_start - d->start : D - 1u;
    measure(d->sequence, d->start, limit, sectors, rows);
}

static bool read_legacy(unsigned slot, struct legacy *l)
{
    uint8_t h[ENTRY_READ];
    *l = (struct legacy){0};
    if (w25q128_read(legacy_base(slot), h, sizeof h) != FLASH_OK || get32(h) != FLIGHT_REC_LEGACY_MAGIC ||
        get32(h + HEADER_BYTES - 4u) != crc32(h, HEADER_BYTES - 4u)) return false;
    const uint8_t *s = h + SUMMARY;
    *l = (struct legacy){.sequence = get32(h + 4), .started_ms = get32(h + 8), .mode = h[13], .preview = h[14],
        .exported = export_state(h), .marked = h[FLIGHT_REC_MARK_OVERWRITTEN] == 0u, .valid = true};
    if (get32(s) == FLIGHT_REC_END_MAGIC && get32(s + 28) == crc32(s, 28u)) {
        l->rows = get32(s + 4); l->duration_ms = get32(s + 8); l->dropped = get32(s + 12);
        l->end_reason = s[16]; l->complete = 1;
    } else {
        const uint32_t max = (FLIGHT_REC_LEGACY_SLOT - FLIGHT_REC_LEGACY_DATA) / ROW;
        l->rows = first_erased(legacy_base(slot) + FLIGHT_REC_LEGACY_DATA, max);
        l->duration_ms = l->rows * AUX_EVERY / (AUX_EVERY + 2u) * (1000u / ROW_HZ); /* format 3 */
        l->complete = 0;
    }
    l->used = (FLIGHT_REC_LEGACY_DATA + l->rows * ROW + SECTOR - 1u) / SECTOR;
    return true;
}

/* Physical sector p lies in the absolute span [FIRST_SECTOR, end_abs) that
 * format-4 runs have written (or will have, for a planned end). */
static bool covered(uint32_t p, uint32_t end_abs)
{
    if (end_abs <= FLIGHT_REC_FIRST_SECTOR) return false;
    const uint32_t span = end_abs - FLIGHT_REC_FIRST_SECTOR;
    return span >= D || (p + D - FLIGHT_REC_FIRST_SECTOR) % D < span;
}
static bool legacy_hit(unsigned slot, uint32_t used, uint32_t end_abs)
{
    for (uint32_t i = 0; i < used; ++i) if (covered(slot * LEGACY_SECTORS + i, end_abs)) return true;
    return false;
}

static void publish_entry(unsigned index, const struct entry *e)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    shared.list[index] = *e;
    OS_EXIT_CRITICAL();
}

/* The newest valid run in the directory. */
static bool find_newest(uint32_t *sequence)
{
    bool found = false;
    for (uint32_t slot = 0; slot < FLIGHT_REC_DIR_SLOTS; ++slot) {
        uint8_t head[8];
        if (w25q128_read(FLIGHT_REC_DIR_BASE + slot * PAGE, head, sizeof head) != FLASH_OK) continue;
        const uint32_t seq = get32(head + 4);
        if (get32(head) != FLIGHT_REC_MAGIC || seq % FLIGHT_REC_DIR_SLOTS != slot || !seq) continue;
        if (found && (int32_t)(seq - *sequence) <= 0) continue;
        struct dir_entry d;
        if (read_dir(seq, &d)) { *sequence = seq; found = true; }
    }
    return found;
}

/* Rebuild the list, the head position and the space check for the next run. */
static void rescan(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const unsigned minutes = plan_minutes();
    OS_EXIT_CRITICAL();
    planned_minutes = minutes;
    const uint32_t need = flight_rec_sectors_for(minutes);
    struct dir_entry d;
    const bool have_dir = find_newest(&newest_seq);
    head_abs = FLIGHT_REC_FIRST_SECTOR;
    if (have_dir && read_dir(newest_seq, &d)) {
        uint32_t sectors, rows;
        extent(&d, 0u, &sectors, &rows);
        head_abs = d.start + sectors;
    }
    uint32_t next_seq = have_dir ? newest_seq + 1u : 1u;
    for (unsigned s = 0; s < FLIGHT_REC_LEGACY_SLOTS; ++s)
        if (read_legacy(s, &legacy[s]) && (int32_t)(legacy[s].sequence + 1u - next_seq) > 0)
            next_seq = legacy[s].sequence + 1u;
    /* Data older than lost_before is gone; the next run takes the sectors of
     * [lost_before, window_end) as well. */
    const uint32_t lost_before = head_abs > D ? head_abs - D : 0u;
    const uint32_t window_end = head_abs + need > D ? head_abs + need - D : 0u;
    uint32_t block_seq = NO_BLOCK, block_bytes = 0, block_start = UINT32_MAX, open_count = 0;
    unsigned listed = 0;
    uint32_t next_start = 0;
    oldest_live = next_seq;
    /* The directory slot of the next run erases a whole directory sector at
     * its first slot (or when the slot holds anything). */
    const uint32_t next_slot = next_seq % FLIGHT_REC_DIR_SLOTS;
    const bool reuse = next_slot % SLOTS_PER_SECTOR == 0u || !blank(dir_addr(next_seq), PAGE);
    const uint32_t reuse_sector = next_slot / SLOTS_PER_SECTOR;
    for (uint32_t back = 0; have_dir && back < FLIGHT_REC_DIR_SLOTS; ++back) {
        const uint32_t seq = newest_seq - back;
        if (!seq) break;
        if (!read_dir(seq, &d)) { next_start = 0; continue; }
        uint32_t sectors, rows;
        extent(&d, next_start, &sectors, &rows);
        next_start = d.start;
        const uint32_t end = d.start + sectors;
        const uint32_t from = d.start > lost_before ? d.start : lost_before;
        const bool alive = end > from;
        if (alive) oldest_live = seq;
        const uint32_t first_row = from > d.start ? (from - d.start) * SROWS : 0u;
        const uint32_t bytes = rows > first_row ? (rows - first_row) * ROW : 0u;
        if (unexported(d.b) && alive && bytes) {
            ++open_count;
            const bool in_way = from < window_end ||
                (reuse && (seq % FLIGHT_REC_DIR_SLOTS) / SLOTS_PER_SECTOR == reuse_sector);
            if (in_way && from < block_start) { block_start = from; block_seq = seq; block_bytes = bytes; }
        }
        const bool marked = d.b[FLIGHT_REC_MARK_OVERWRITTEN] == 0u;
        if (((alive && bytes) || marked) && listed < FLIGHT_REC_LIST) {
            const uint8_t *s = d.b + SUMMARY;
            const struct entry e = {.sequence = seq, .started_ms = get32(d.b + 8), .start = d.start,
                .rows = rows, .first_row = alive ? first_row : rows,
                .duration_ms = d.summary ? get32(s + 8) : rows * 1000u / FLIGHT_REC_ROW_HZ,
                .dropped = d.summary ? cap16(get32(s + 12)) : 0u,
                .mode = d.b[13], .preview = d.b[14], .end_reason = d.summary ? s[16] : 0u,
                .exported = export_state(d.b),
                .overwritten = (uint8_t)((first_row ? 1u : 0u) | (marked ? 2u : 0u) | (alive && bytes ? 0u : 4u)),
                .format = d.b[50], .complete = d.summary ? 1 : 0};
            publish_entry(listed++, &e);
        }
    }
    /* Old slots, newest first, after every format-4 run. */
    bool pending[FLIGHT_REC_LEGACY_SLOTS];
    for (unsigned s = 0; s < FLIGHT_REC_LEGACY_SLOTS; ++s) pending[s] = legacy[s].valid;
    for (;;) {
        int pick = -1;
        for (unsigned s = 0; s < FLIGHT_REC_LEGACY_SLOTS; ++s)
            if (pending[s] && (pick < 0 || legacy[s].sequence > legacy[pick].sequence)) pick = (int)s;
        if (pick < 0) break;
        pending[pick] = false;
        const struct legacy *l = &legacy[pick];
        const bool alive = l->rows && !legacy_hit((unsigned)pick, l->used, head_abs);
        if (!l->exported && alive) {
            ++open_count;
            /* The next run takes the absolute sectors [head_abs, head_abs + need).
             * An old slot s is reached at absolute D + s * 256: compared with a
             * ring run by the absolute position its data had (s * 256), so the
             * record reported is the one that would be overwritten first. */
            const uint32_t key = (uint32_t)pick * LEGACY_SECTORS;
            if (key < block_start && legacy_hit((unsigned)pick, l->used, head_abs + need)) {
                block_seq = l->sequence; block_bytes = l->rows * ROW; block_start = key;
            }
        }
        if ((alive || l->marked) && listed < FLIGHT_REC_LIST) {
            const struct entry e = {.sequence = l->sequence, .started_ms = l->started_ms, .rows = l->rows,
                .first_row = alive ? 0u : l->rows, .duration_ms = l->duration_ms,
                .dropped = cap16(l->dropped), .slot = (uint16_t)pick,
                .mode = l->mode, .preview = l->preview, .end_reason = l->end_reason, .exported = l->exported,
                .overwritten = (uint8_t)((l->marked ? 2u : 0u) | (alive ? 0u : 4u)), .format = 3u,
                .complete = l->complete};
            publish_entry(listed++, &e);
        }
    }
    OS_ENTER_CRITICAL();
    shared.list_count = listed;
    shared.block_seq = block_seq; shared.block_bytes = block_bytes;
    shared.next_seq = next_seq; shared.need = need; shared.unexported = open_count;
    shared.scan = SCAN_READY;
    OS_EXIT_CRITICAL();
    dirty = false;
}

void flight_rec_open(void) { rescan(); }

void flight_rec_absent(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    shared.scan = SCAN_ABSENT;
    OS_EXIT_CRITICAL();
}

/* ---- writing a run */

static void flush_page(void)
{
    if (!page_dirty) return;
    (void)program_rows(page_addr + page_lo, page + page_lo, page_hi - page_lo);
    page_dirty = false;
}

static void put_byte(uint32_t address, uint8_t value)
{
    const uint32_t base = address & ~(uint32_t)(PAGE - 1u);
    if (!page_dirty || base != page_addr) {
        flush_page();
        page_addr = base;
        for (unsigned i = 0; i < PAGE; ++i) page[i] = 0xffu;
        page_lo = PAGE; page_hi = 0;
        page_dirty = true;
    }
    const unsigned at = address - base;
    page[at] = value;
    if (at < page_lo) page_lo = at;
    if (at + 1u > page_hi) page_hi = at + 1u;
}

/* The current run notes the first unexported run it overwrote (164..167). */
static void note_victim(uint32_t sequence)
{
    if (run.victim_noted) return;
    uint8_t v[4];
    put32(v, sequence);
    (void)program(run.entry + FLIGHT_REC_MARK_VICTIM, v, sizeof v);
    run.victim_noted = true;
}

/* Before the ring erases absolute sector abs: an unexported run that loses
 * data there gets its overwritten mark (directory byte 162). */
static void before_erase(uint32_t abs)
{
    const uint32_t phys = abs % D;
    if (phys < FLIGHT_REC_FIRST_SECTOR && !covered(phys, abs)) {
        /* First format-4 visit of an old slot. */
        const unsigned slot = phys / LEGACY_SECTORS;
        if (run.legacy_checked & (1u << slot)) return;
        run.legacy_checked |= 1u << slot;
        uint8_t h[HEADER_BYTES + 40u];
        if (w25q128_read(legacy_base(slot), h, sizeof h) != FLASH_OK || get32(h) != FLIGHT_REC_LEGACY_MAGIC ||
            get32(h + HEADER_BYTES - 4u) != crc32(h, HEADER_BYTES - 4u) || !unexported(h)) return;
        if (phys != slot * LEGACY_SECTORS) program_byte(legacy_base(slot) + FLIGHT_REC_MARK_OVERWRITTEN, 0u);
        note_victim(get32(h + 4));
        return;
    }
    if (abs < D) return;
    const uint32_t old = abs - D;
    while ((int32_t)(run.victim_seq - run.sequence) < 0) {
        if (!run.victim_valid) {
            struct dir_entry d, next;
            if (!read_dir(run.victim_seq, &d)) { ++run.victim_seq; continue; }
            const uint32_t following = run.victim_seq + 1u == run.sequence ? run.start :
                                       read_dir(run.victim_seq + 1u, &next) ? next.start : 0u;
            uint32_t sectors, rows;
            extent(&d, following, &sectors, &rows);
            run.victim_start = d.start; run.victim_end = d.start + sectors;
            run.victim_unexported = unexported(d.b);
            run.victim_marked = d.b[FLIGHT_REC_MARK_OVERWRITTEN] == 0u;
            run.victim_valid = true;
        }
        if (old >= run.victim_end) { run.victim_valid = false; ++run.victim_seq; continue; }
        if (old < run.victim_start || !run.victim_unexported) return;
        if (!run.victim_marked) {
            program_byte(dir_addr(run.victim_seq) + FLIGHT_REC_MARK_OVERWRITTEN, 0u);
            run.victim_marked = true;
        }
        note_victim(run.victim_seq);
        return;
    }
}

/* Erase the run's k-th sector and tag it. */
static void open_sector(uint32_t k)
{
    const uint32_t abs = run.start + k;
    before_erase(abs);
    const uint32_t began = OSTimeGet();
    (void)w25q128_erase_sector(sector_addr(abs));
    const uint32_t spent = OSTimeGet() - began;
    if (spent > stats.max_erase_ms) stats.max_erase_ms = spent;
    uint8_t tag[FLIGHT_REC_TAG];
    put16(tag, FLIGHT_REC_TAG_MAGIC); put16(tag + 2, k); put32(tag + 4, run.sequence);
    (void)program(sector_addr(abs), tag, sizeof tag);
    run.sectors = k + 1u;
}

static void start_run(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const struct flight_rec_start start = shared.start;
    const uint32_t started_ms = shared.started_ms, sequence = shared.next_seq, need = shared.need;
    OS_EXIT_CRITICAL();
    const uint32_t entry = dir_addr(sequence);
    const uint32_t slot = sequence % FLIGHT_REC_DIR_SLOTS;
    if (slot % SLOTS_PER_SECTOR == 0u || !blank(entry, PAGE))
        (void)w25q128_erase_sector(FLIGHT_REC_DIR_BASE + (slot / SLOTS_PER_SECTOR) * SECTOR);
    run = (struct run_state){.sequence = sequence, .start = head_abs, .cap = D - 1u, .entry = entry,
                             .victim_seq = oldest_live};
    stats.max_gap_ms = stats.max_erase_ms = 0;
    stats.last_drain_ms = OSTimeGet();
    uint8_t head[HEADER_BYTES];
    for (unsigned i = 0; i < sizeof head; ++i) head[i] = 0xffu;
    put32(head, FLIGHT_REC_MAGIC); put32(head + 4, sequence); put32(head + 8, started_ms);
    head[12] = 2u; head[13] = start.mode; head[14] = start.preview; head[15] = start.cells;
    for (unsigned i = 0; i < 9u; ++i) put16(head + 16 + 2u * i, start.gains[i]);
    put16(head + 34, start.hover_permille); put16(head + 36, start.ground_mm);
    put16(head + 38, (uint16_t)start.trim_cdeg[0]); put16(head + 40, (uint16_t)start.trim_cdeg[1]);
    put16(head + 42, start.manual_tune[0]); put16(head + 44, start.manual_tune[1]);
    put16(head + 46, ROW_HZ); put16(head + 48, AUX_EVERY);
    head[50] = 4u; /* row format: 2 lift stick in aux 24..25; 3 controller rows; 4 types 4..6 */
    put32(head + 52, run.start); put16(head + 56, need); head[58] = (uint8_t)planned_minutes;
    head[59] = start.reset_cause; head[60] = start.reset_unconfirmed; head[61] = start.bor_bits;
    head[62] = start.clock_source; head[63] = start.imu_power_resets;
    put32(head + 124, crc32(head, 124u));
    (void)program(entry, head, sizeof head);
    page_dirty = false;
    open_sector(0u);
    const struct entry info = {.sequence = sequence, .started_ms = started_ms, .start = run.start,
        .mode = start.mode, .preview = start.preview, .format = 4u, .complete = -1};
    /* Newest first: shift the list down by one for the run being written. */
    OS_ENTER_CRITICAL();
    unsigned n = shared.list_count < FLIGHT_REC_LIST ? shared.list_count + 1u : FLIGHT_REC_LIST;
    OS_EXIT_CRITICAL();
    while (n-- > 1u) {
        OS_ENTER_CRITICAL();
        shared.list[n] = shared.list[n - 1u];
        OS_EXIT_CRITICAL();
    }
    OS_ENTER_CRITICAL();
    shared.list[0] = info;
    if (shared.list_count < FLIGHT_REC_LIST) ++shared.list_count;
    shared.claim = false;
    shared.next_seq = sequence + 1u;
    if (shared.state == REC_STARTING) shared.state = REC_RECORDING;
    OS_EXIT_CRITICAL();
}

/* Move rows from the RAM ring into Flash pages; erase one sector ahead. */
static void drain(void)
{
    const uint32_t now = OSTimeGet();
    if (now - stats.last_drain_ms > stats.max_gap_ms) stats.max_gap_ms = now - stats.last_drain_ms;
    stats.last_drain_ms = now;
    for (unsigned n = 0; n < DRAIN_ROWS_PER_PASS; ++n) {
        uint8_t row[ROW];
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const bool have = shared.count != 0;
        if (have) {
            const uint8_t *from = shared.ring + shared.head * ROW;
            for (unsigned i = 0; i < ROW; ++i) row[i] = from[i];
            shared.head = (shared.head + 1u) % FLIGHT_REC_RING_ROWS;
            --shared.count;
        }
        OS_EXIT_CRITICAL();
        if (!have) break;
        const uint32_t k = run.rows / SROWS, j = run.rows % SROWS;
        if (k >= run.cap) { ++run.overflow; continue; }
        if (k >= run.sectors) open_sector(k);
        const uint32_t address = sector_addr(run.start + k) + FLIGHT_REC_TAG + j * ROW;
        for (unsigned i = 0; i < ROW; ++i) put_byte(address + i, row[i]);
        ++run.rows;
    }
    /* Erase the next sector while half of the current one is still free. */
    const uint32_t k = run.rows / SROWS;
    if (run.rows % SROWS >= SROWS / 2u && run.sectors == k + 1u && k + 1u < run.cap) {
        flush_page();
        open_sector(k + 1u);
    }
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    if (shared.list_count && shared.list[0].sequence == run.sequence) shared.list[0].rows = run.rows;
    OS_EXIT_CRITICAL();
}

static void finish_run(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const uint32_t duration = shared.ended_ms - shared.started_ms, dropped = shared.dropped + run.overflow;
    const uint32_t produced = shared.produced, peak = shared.peak;
    const uint8_t reason = shared.end_reason;
    OS_EXIT_CRITICAL();
    const uint32_t kept = produced > dropped ? produced - dropped : 0u;
    const uint32_t coverage = produced ? (uint32_t)(((uint64_t)kept * 1000u + produced / 2u) / produced) : 1000u;
    flush_page();
    uint8_t sum[32];
    for (unsigned i = 0; i < sizeof sum; ++i) sum[i] = 0xffu;
    put32(sum, FLIGHT_REC_END_MAGIC); put32(sum + 4, run.rows); put32(sum + 8, duration);
    put32(sum + 12, dropped); sum[16] = reason; sum[17] = run.overflow ? 1u : 0u;
    put16(sum + 18, run.sectors);
    put16(sum + 20, coverage); put16(sum + 22, cap16(peak));
    put16(sum + 24, cap16(stats.max_erase_ms)); put16(sum + 26, cap16(stats.max_gap_ms));
    put32(sum + 28, crc32(sum, 28u));
    (void)program(run.entry + SUMMARY, sum, sizeof sum);
    rescan();
    OS_ENTER_CRITICAL();
    shared.state = REC_IDLE;
    OS_EXIT_CRITICAL();
}

/* ---- export-confirm and discard */

static void apply_marks(void)
{
    for (;;) {
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const bool have = shared.mark_count != 0;
        uint32_t sequence = 0;
        bool discard = false;
        if (have) {
            sequence = shared.marks[0].sequence; discard = shared.marks[0].discard;
            for (unsigned i = 1; i < shared.mark_count; ++i) shared.marks[i - 1u] = shared.marks[i];
            --shared.mark_count;
        }
        OS_EXIT_CRITICAL();
        if (!have) return;
        /* The run's directory page, else the old slot holding it. */
        uint32_t base = UINT32_MAX;
        struct dir_entry d;
        if (read_dir(sequence, &d)) base = dir_addr(sequence);
        for (unsigned s = 0; base == UINT32_MAX && s < FLIGHT_REC_LEGACY_SLOTS; ++s) {
            uint8_t h[HEADER_BYTES];
            if (w25q128_read(legacy_base(s), h, sizeof h) == FLASH_OK && get32(h) == FLIGHT_REC_LEGACY_MAGIC &&
                get32(h + 4) == sequence && get32(h + HEADER_BYTES - 4u) == crc32(h, HEADER_BYTES - 4u))
                base = legacy_base(s);
        }
        if (base == UINT32_MAX) continue;
        /* Only these bytes are programmed, from 0xff to 0x00; nothing is erased. */
        program_byte(base + FLIGHT_REC_MARK_EXPORTED, 0u);
        if (discard) program_byte(base + FLIGHT_REC_MARK_DISCARDED, 0u);
        OS_ENTER_CRITICAL();
        for (unsigned i = 0; i < shared.list_count; ++i)
            if (shared.list[i].sequence == sequence && shared.list[i].exported != 2u)
                shared.list[i].exported = discard ? 2u : 1u;
        OS_EXIT_CRITICAL();
        dirty = true;
    }
}

/* ---- export */

static bool send(uint8_t type, uint16_t index, uint16_t id, const uint8_t payload[ROW])
{
    uint8_t frame[REMOTE_PID_FRAME_SIZE];
    remote_row_encode(frame, type, index, id, payload);
    return serial_write_preview((const char *)frame, sizeof frame);
}

static void export_done(void)
{
    ex.active = false;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    shared.exporting = false;
    OS_EXIT_CRITICAL();
}

/* Old slot: exactly the v3 frames (0x56, 16-bit index). */
static void export_legacy(uint32_t now)
{
    const uint32_t base = legacy_base(ex.e.slot);
    for (unsigned n = 0; n < EXPORT_FRAMES_PER_PASS; ++n) {
        uint8_t payload[ROW];
        uint16_t index;
        if (ex.chunk < HEADER_CHUNKS) {
            for (unsigned i = 0; i < ROW; ++i) payload[i] = 0xffu;
            const uint32_t offset = ex.chunk * ROW;
            const unsigned length = offset + ROW <= PAGE ? ROW : PAGE - offset;
            if (w25q128_read(base + offset, payload, length) != FLASH_OK) ex.status = 1;
            index = (uint16_t)(FLIGHT_REC_HEADER_INDEX + ex.chunk);
        } else if (ex.row < ex.e.rows && !ex.status) {
            if (w25q128_read(base + FLIGHT_REC_LEGACY_DATA + ex.row * ROW, payload, ROW) != FLASH_OK)
                { ex.status = 1; continue; }
            index = (uint16_t)ex.row;
        } else {
            for (unsigned i = 0; i < ROW; ++i) payload[i] = 0;
            put32(payload, ex.e.rows); payload[4] = ex.status;
            index = FLIGHT_REC_END_INDEX;
        }
        /* v3 frames carry the run's sequence (low 16 bits) where ring frames carry
         * the high half of the index: the station drops 0x56 rows of another id. */
        if (!send(REMOTE_FLIGHT_ROW_TYPE, index, (uint16_t)ex.e.sequence, payload)) break;
        ex.progress_ms = now;
        if (index == FLIGHT_REC_END_INDEX) { export_done(); return; }
        if (ex.chunk < HEADER_CHUNKS) ++ex.chunk; else ++ex.row;
    }
}

static void export_v2(uint32_t now)
{
    unsigned frames = 0, reads = 0;
    while (frames < EXPORT_FRAMES_PER_PASS && reads < EXPORT_READS_PER_PASS) {
        uint8_t payload[ROW];
        uint32_t index;
        bool row = false;
        if (ex.chunk < HEADER_CHUNKS) {
            for (unsigned i = 0; i < ROW; ++i) payload[i] = 0xffu;
            const uint32_t offset = ex.chunk * ROW;
            const unsigned length = offset + ROW <= PAGE ? ROW : PAGE - offset;
            if (w25q128_read(dir_addr(ex.e.sequence) + offset, payload, length) != FLASH_OK) ex.status = 1;
            index = FLIGHT_REC_V2_HEADER + ex.chunk;
        } else if (ex.row < ex.e.rows && !ex.status) {
            const uint32_t k = ex.row / SROWS;
            ++reads;
            if (k != ex.checked) {
                /* The ring may have taken this sector since the list was made. */
                if (!tag_matches(ex.e.start + k, ex.e.sequence, k)) { ex.status = 2; continue; }
                ex.checked = k;
            }
            if (w25q128_read(sector_addr(ex.e.start + k) + FLIGHT_REC_TAG + (ex.row % SROWS) * ROW,
                             payload, ROW) != FLASH_OK) { ex.status = 1; continue; }
            if (ex.mask && (payload[0] > 15u || !(ex.mask & (1u << payload[0])))) { ++ex.row; continue; }
            index = ex.row;
            row = true;
        } else {
            for (unsigned i = 0; i < ROW; ++i) payload[i] = 0;
            put32(payload, ex.e.rows); payload[4] = ex.status;
            put32(payload + 6, ex.first); put32(payload + 10, ex.sent); put32(payload + 14, ~ex.crc);
            put16(payload + 18, ex.mask); put32(payload + 20, ex.e.sequence);
            index = FLIGHT_REC_V2_END;
        }
        if (!send(FLIGHT_REC_FRAME_V2, (uint16_t)index, (uint16_t)(index >> 16), payload)) break;
        ++frames;
        ex.progress_ms = now;
        if (index == FLIGHT_REC_V2_END) { export_done(); return; }
        if (row) { ex.crc = crc_step(ex.crc, payload, ROW); ++ex.sent; ++ex.row; }
        else ++ex.chunk;
    }
}

static void export_pass(uint32_t now)
{
    {
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const bool cancel = shared.export_cancel;
        shared.export_cancel = false;
        OS_EXIT_CRITICAL();
        if (cancel) { if (ex.active) export_done(); return; }
    }
    if (!ex.active) {
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const bool start = shared.export_pending && shared.state == REC_IDLE;
        if (start) {
            ex.e = shared.export_entry; ex.first = shared.export_first; ex.mask = shared.export_mask;
            shared.export_pending = false; shared.exporting = true;
        }
        OS_EXIT_CRITICAL();
        if (!start) return;
        ex.active = true; ex.legacy = ex.e.format != 4u; ex.chunk = 0; ex.status = 0;
        ex.row = ex.legacy || ex.first > ex.e.first_row ? ex.first : ex.e.first_row;
        ex.first = ex.row; ex.sent = 0; ex.crc = UINT32_MAX; ex.checked = UINT32_MAX;
        ex.progress_ms = now;
    }
    if (ex.legacy) export_legacy(now); else export_v2(now);
    if (ex.active && now - ex.progress_ms > EXPORT_STALL_MS) export_done();
}

bool flight_rec_service(uint32_t now)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const enum rec_state state = shared.state;
    const bool claim = shared.claim;
    const bool replan = plan_minutes() != planned_minutes;
    const bool scanned = shared.scan == SCAN_READY;
    OS_EXIT_CRITICAL();
    if (!scanned) return false;
    apply_marks();
    /* Even a run that already ended (stopped before this pass) gets its space. */
    if (claim) {
        if (ex.active) export_done();
        start_run();
    }
    if (state != REC_IDLE || claim) {
        drain();
        OS_ENTER_CRITICAL();
        const bool done = shared.state == REC_ENDING && shared.count == 0;
        OS_EXIT_CRITICAL();
        if (done) finish_run();
        return true;
    }
    if (dirty || replan) rescan();
    export_pass(now);
    OS_ENTER_CRITICAL();
    const bool pending = shared.export_pending;
    OS_EXIT_CRITICAL();
    return ex.active || pending;
}
