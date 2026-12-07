#ifndef FLIGHT_RECORDER_H
#define FLIGHT_RECORDER_H
/* On-board flight recorder. Every stage run (preview or live, hop to landing)
 * is written to the W25Q128 by the board itself, so a flight is kept even when
 * the telemetry link drops.
 *
 * v3.1 layout (row format 4), addresses 0 .. 14 MiB:
 *   data ring   sectors 0 .. FLIGHT_REC_DATA_SECTORS-1: one continuous ring of
 *               4 KiB sectors. A run takes the sectors after the previous run
 *               (variable length) and the ring overwrites the oldest data.
 *               Positions are counted as absolute sector numbers that never
 *               wrap (physical sector = absolute % FLIGHT_REC_DATA_SECTORS), so
 *               what an older run has lost is plain arithmetic.
 *               Every sector starts with an 8-byte tag (0 magic 'F','S' u16,
 *               2 sector index within its run u16, 4 run sequence u32) and
 *               holds 146 rows of 28 bytes after it (8 + 146 * 28 = 4096):
 *               row r of a run is row r % 146 of its sector r / 146. A sector
 *               is tagged as soon as it is erased for the run, so a run cut by
 *               power loss is measured by its tags and its first erased row.
 *   directory   FLIGHT_REC_DIR_SECTORS sectors right below 14 MiB: one 256-byte
 *               page per run, slot = sequence % FLIGHT_REC_DIR_SLOTS. Because
 *               the metadata lives here, a run whose data the ring has partly
 *               overwritten is still listed with what survives.
 *     0..127   start header (programmed at take-off), CRC-32 of 0..123 at 124:
 *              0 magic "FLR2", 4 sequence, 8 started_ms, 12 header version 2,
 *              13 mode, 14 preview, 15 cells, 16..33 roll/pitch/yaw P,I,D
 *              (thousandths), 34 hover permille, 36 ground mm, 38/40 trim
 *              roll/pitch 0.01 deg, 42/44 hop TUNE level gain/rate limit,
 *              46 control-row Hz (50), 48 aux every (5), 50 row format (4),
 *              51 0xff, 52 start sector (absolute, u32), 56 planned sectors
 *              (u16), 58 record-minutes parameter (u8); board state when the
 *              run started: 59 reset cause of this boot (platform_guard.h,
 *              0 power-on .. 6), 60 that cause still awaiting confirmation
 *              (0/1), 61 BOR_LEV bits (0 = 2.70 V, 3 = off), 62 clock source
 *              (board.h: 1 crystal, 2 internal), 63 IMU power-loss restarts
 *              since boot (u8, saturating); 64..123 0xff.
 *     128..159 summary (programmed when the run ends), CRC-32 of 128..155 at
 *              156: 128 "FEND", 132 rows, 136 duration ms, 140 dropped rows,
 *              144 end reason, 145 overflow (1 = space limit hit),
 *              146 sectors used (u16, including the one erased ahead),
 *              148 coverage: rows kept per 1000 rows produced (u16),
 *              150 RAM ring high-water mark in rows (u16), 152 longest
 *              sector erase ms (u16), 154 longest gap between two Flash task
 *              drains ms (u16). 0xffff when absent in older records.
 *     160      exported: 0xff fresh, 0x00 after FREC export-confirm (never erased)
 *     161      discarded: 0x00 after FREC discard (counts as exported)
 *     162      overwritten: 0x00 once the ring overwrote part of this run
 *              while it was not exported
 *     164..167 first unexported sequence this run overwrote (0xffffffff none)
 *   The marks 160/161 are also used in the header page of an old 1 MiB slot,
 *   whose bytes 160..255 were never programmed.
 *
 * Old records (row format <= 3, "FLR1", 12 slots of 1 MiB from address 0) are
 * still listed and exported in their old frame format until the ring reaches
 * their slot. The first v3.1 run starts at 12 MiB, after the old slots, so
 * they survive the longest.
 *
 * Row types, 28 bytes each, byte 0 = type, bytes 2..3 = ms since the run
 * started (low 16 bits), little-endian:
 *   1  50 Hz attitude, rates, rate targets, knob/thrust, DShot, height cm, flags
 *   2  10 Hz battery, height, climb, flow velocity and position, sticks
 *   3  10 Hz height/climb targets, climb integral, speed plan, attitude
 *           targets, wind trim, position lock, heading (row format >= 3)
 *   4  50 Hz fusion (row format 4):
 *        1 flags: 1 range valid, 2 baro valid, 4 accel valid, 8 height ok,
 *                 16 run active, 32 preview
 *        4 range slant mm (u16, 0xffff none), 6 pressure Pa - 80000 (u16,
 *        0xffff none), 8 vertical accel mm/s^2 (s16), 10 h mm (s16),
 *        12 v mm/s (s16), 14 accel bias mm/s^2 (s16), 16 baro offset cm (s16),
 *        18 range innovation mm (s16), 20 baro innovation mm (s16),
 *        22 source, 23 health (STAGE_FH_*), 24 step-test phase,
 *        25 step-test kind, 26 range age ms (u8, 255 = older or none),
 *        27 baro age 10 ms (u8, 255 = older or none)
 *   5  10 Hz horizontal, heading, vibration (row format 4):
 *        1 flags: 1 flow valid, 2 mag valid, 4 mag_ok, 8 xy ok, 16 flow time
 *                 uncertain, 32 accel calibrated, 64 mag calibrated
 *        4/6 raw flow x/y (s16, native units), 8/10 fused hvx/hvy mm/s (s16),
 *        12/14/16 magnetometer x/y/z raw counts (s16, before calibration),
 *        18 mag heading 0.01 deg (u16, 0..35999), 20/21/22 vibration x/y/z
 *        0.1 m/s^2 (u8, saturating), 23 flow quality, 24 clip count of the
 *        run (u16), 26 fault injection mask, 27 0
 *   7  gap marker: written where rows were dropped (RAM ring full), before
 *        the next kept row, so post-flight analysis sees the hole:
 *        2 ms of the last lost row (low 16 bits, like every row),
 *        4 rows lost in this gap (u32), 8 rows lost in the run so far (u32),
 *        12 ms of the first lost row (low 16 bits), 14..27 0
 *   8  10 Hz diagnostics:
 *        1 flags: 1 IMU valid, 2 an IMU power-loss restart in this run,
 *          4 I2C errors rose since the previous row,
 *        4/6/8 rate PID P roll/pitch/yaw, 10/12/14 I, 16/18/20 D, in
 *          1/10000 of the motor authority (s16; D = -Kd x filtered rate
 *          change, I = the integral state, P = Kp x (target - rate)),
 *        22 IMU die temperature 0.01 C (s16, MPU6050 TEMP_OUT / 340 + 36.53),
 *        24 I2C bus errors since boot (u16, wrapping: NACK + timeout +
 *          stuck + bus error), 26 longest interval between two IMU samples
 *          the control used since the previous row, 0.1 ms (u8, saturating),
 *        27 IMU samples the control used since the previous row (u8)
 *   6  event, one row per controller event (row format 4):
 *        1 STAGE_EV_* bits 0-7 (bits 8-15 in byte 27), 4 ms since the run started (u32), 8 mode,
 *        9 link reason, 10 station target, 11 SWA level (3 none),
 *        12 fusion source, 13 fusion health, 14 step-test kind, 15 phase,
 *        16 abort reason, 17 beeper pattern, 18 height mm (u16),
 *        20 climb mm/s (s16), 22 collective permille (u16), 24 battery mV
 *        (u16), 26 flags (1 rc ok, 2 rc loss, 4 on ground, 8 land request),
 *        27 STAGE_EV_* bits 8-15 (0 in older format-4 rows)
 * Rates: 50 + 10 + 10 + 50 + 10 + 10 = 140 rows/s = 3920 B/s, 0.96 sectors/s.
 *
 * Export over the Bluetooth link (binary 'F', value k, token = first row to
 * send, stamp = row-type mask: bit t = type t, 0 = all): 36-byte frames
 * remote_row_encode(type, index, id, payload). Format 4 runs use type 0x55
 * and a 32-bit index = id << 16 | index: 0xffff0000 + n the n-th 28-byte
 * chunk of the directory page (10 chunks, the last padded with 0xff),
 * 0..0xfffeffff a row number, 0xffffffff the end (payload: 0 rows in the run
 * u32, 4 status (0 ok, 1 Flash read error, 2 data overwritten), 5 0,
 * 6 first row sent u32, 10 rows sent u32, 14 CRC-32 of the sent row payloads
 * in order u32, 18 type mask u16, 20 sequence u32, 24..27 0). Rows already
 * overwritten by the ring are skipped. Old runs keep type 0x56 frames:
 * index 0xf000+n header chunks, row index, 0xffff end (rows, status).
 *
 * The motor task produces rows into a RAM ring; only the board Flash task
 * touches the SPI Flash. */
#include <stdbool.h>
#include <stdint.h>
#include "w25q128.h"

enum {
    FLIGHT_REC_ROW = 28u,
    FLIGHT_REC_REGION = 14u * 1024u * 1024u,
    FLIGHT_REC_DIR_SECTORS = 32u,
    FLIGHT_REC_DIR_SLOTS = FLIGHT_REC_DIR_SECTORS * (W25Q128_SECTOR_SIZE / W25Q128_PAGE_SIZE),
    FLIGHT_REC_DIR_BASE = FLIGHT_REC_REGION - FLIGHT_REC_DIR_SECTORS * W25Q128_SECTOR_SIZE,
    FLIGHT_REC_DATA_SECTORS = FLIGHT_REC_DIR_BASE / W25Q128_SECTOR_SIZE,
    FLIGHT_REC_TAG = 8u,
    FLIGHT_REC_SECTOR_ROWS = (W25Q128_SECTOR_SIZE - FLIGHT_REC_TAG) / FLIGHT_REC_ROW,
    FLIGHT_REC_ROW_HZ = 140u,           /* rows per second of a run (see above) */
    FLIGHT_REC_ROW_DIAG = 8u,           /* diagnostics row type */
    /* RAM ring: 1024 rows = 28 KiB (~7.3 s at 140 rows/s). A 400 ms worst-case
     * W25Q128JV sector erase takes <7 % of the ring. */
    FLIGHT_REC_RING_ROWS = 1024u,
    FLIGHT_REC_ROW_GAP = 7u,            /* gap marker row type */
    FLIGHT_REC_LIST = 48u,              /* newest runs the list (FREC,k) shows */
    FLIGHT_REC_MAGIC = 0x32524c46u,     /* "FLR2" */
    FLIGHT_REC_LEGACY_MAGIC = 0x31524c46u, /* "FLR1" */
    FLIGHT_REC_END_MAGIC = 0x444e4546u, /* "FEND" */
    FLIGHT_REC_TAG_MAGIC = 0x5346u,     /* "FS" */
    FLIGHT_REC_MARK_EXPORTED = 160u, FLIGHT_REC_MARK_DISCARDED = 161u,
    FLIGHT_REC_MARK_OVERWRITTEN = 162u, FLIGHT_REC_MARK_VICTIM = 164u,
    /* Old (row format <= 3) layout, still read. */
    FLIGHT_REC_LEGACY_SLOTS = 12u,
    FLIGHT_REC_LEGACY_SLOT = 1024u * 1024u,
    FLIGHT_REC_LEGACY_DATA = 256u,
    FLIGHT_REC_FIRST_SECTOR = FLIGHT_REC_LEGACY_SLOTS * FLIGHT_REC_LEGACY_SLOT / W25Q128_SECTOR_SIZE,
    /* FREC list values (stage_link.h) and the FREC,0 summary. */
    FLIGHT_REC_INFO_VALUES = 15u,
    FLIGHT_REC_SUMMARY_VALUES = 13u,
    /* Export frames. */
    FLIGHT_REC_FRAME_V2 = 0x55u,
    FLIGHT_REC_HEADER_INDEX = 0xF000u, FLIGHT_REC_END_INDEX = 0xFFFFu,
    FLIGHT_REC_V2_HEADER = 0xffff0000u, FLIGHT_REC_V2_END = 0xffffffffu
};
_Static_assert(FLIGHT_REC_TAG + FLIGHT_REC_SECTOR_ROWS * FLIGHT_REC_ROW == W25Q128_SECTOR_SIZE,
               "a sector holds the tag and whole rows");
_Static_assert(FLIGHT_REC_REGION <= 14u * 1024u * 1024u,
               "flight records stay below the settings, PID archive and log regions");
_Static_assert(FLIGHT_REC_FIRST_SECTOR < FLIGHT_REC_DATA_SECTORS, "old slots lie inside the data ring");

/* What the motor task knows at take-off; packed into the start header. */
struct flight_rec_start {
    uint8_t mode, preview, cells;
    uint16_t gains[9];         /* roll, pitch, yaw P/I/D in thousandths */
    uint16_t hover_permille, ground_mm;
    int16_t trim_cdeg[2];
    uint16_t manual_tune[2];   /* hop group: level gain, rate limit (raw TUNE values) */
    /* Board state at the start (header bytes 59..63). */
    uint8_t reset_cause, reset_unconfirmed, bor_bits, clock_source, imu_power_resets;
};

/* Sectors a run of this many minutes may take (record-minutes parameter). */
uint32_t flight_rec_sectors_for(unsigned minutes);

/* Motor task side. begin() is refused while a previous run is still being
 * flushed, before the recorder has scanned the Flash, and for a preview whose
 * planned space holds an unexported record (a preview never overwrites one;
 * a live start is refused with reason 18 instead). Rows are dropped (and
 * counted) when the ring is full. */
bool flight_rec_begin(const struct flight_rec_start *start, uint32_t now);
void flight_rec_row(const uint8_t row[FLIGHT_REC_ROW]);
void flight_rec_end(uint8_t end_reason, uint32_t now);
bool flight_rec_recording(void);
/* Planned length of the next run in minutes (parameter REC_MINUTES); the
 * Flash task repeats the space check when it changes. */
void flight_rec_plan(unsigned minutes);
/* Space check for the next live start. True when it may start; otherwise the
 * sequence and surviving bytes of the first unexported record in the way
 * (sequence 0: the recorder has not finished scanning the Flash yet). */
bool flight_rec_space(uint32_t *sequence, uint32_t *bytes);
/* k = 1 newest .. FLIGHT_REC_LIST. Values: k, sequence, started_ms, mode,
 * preview, rows, duration_ms, end_reason, dropped, complete (1 summary
 * written, 0 cut short, -1 still recording), exported (0 no, 1 confirmed,
 * 2 discarded), overwritten (bit 0 part of the data is gone, bit 1 the ring
 * overwrote it while unexported, bit 2 nothing survives), bytes that survive,
 * row format (3 old, 4 this layout), first surviving row.
 * False when there is no k-th record. */
bool flight_rec_info(unsigned k, int32_t out[FLIGHT_REC_INFO_VALUES]);
/* FREC,0: 0, records listed, unexported records, blocking sequence (0 none),
 * its surviving bytes, bytes planned for the next run, ring bytes, data rate
 * B/s, next sequence, record minutes, recording (0/1), exporting (0/1),
 * scan state (0 not yet, 1 ready, 2 no Flash). */
void flight_rec_summary(int32_t out[FLIGHT_REC_SUMMARY_VALUES]);
/* Queue an export of flight k over the Bluetooth link from row first, rows
 * of the types in mask only (0 = all); returns its sequence, or 0 when there
 * is no such flight or a run/export is in progress. */
uint32_t flight_rec_export(unsigned k, uint32_t first, uint16_t mask);
/* Export-confirm (discard = false) or discard (true) of the listed run with
 * this sequence: queued for the Flash task, which programs only its mark
 * bytes. False when the queue is full or no listed run has that sequence. */
bool flight_rec_mark(uint32_t sequence, bool discard);
/* Cancel the export queued or in progress (station FREC,3,0, e.g. to skip a
 * preview's download): the Flash task stops before its next frame, no end
 * frame is sent, and the next export starts clean. A run being written is
 * not touched (exports never run during one). True when one was cancelled.
 * Up to six frames already queued on the UART still arrive. */
bool flight_rec_export_cancel(void);

/* Board Flash task side. open() scans once; absent() when there is no Flash:
 * nothing is recorded and nothing blocks a start. service() does the Flash
 * work and returns true while it wants to be called again soon. */
void flight_rec_open(void);
void flight_rec_absent(void);
bool flight_rec_service(uint32_t now);

#endif
