#ifndef BOARD_SETTINGS_H
#define BOARD_SETTINGS_H
/* Everything the operator configures once and expects to find again after a
 * battery change: three-axis rate PID gains, receiver map, hover/ground, flow
 * calibration and mounting, per-stage tuning, level trim, CH8 stop, cell
 * count and (v2) the peripheral preferences: RGB brightness and indicators,
 * screen timeout, and (v3) the flight parameters of stage_params.h. Two
 * W25Q128 sectors below the PID archive hold alternating copies; a torn write
 * leaves the previous copy valid. v1, v2 and v3 copies still load, the missing
 * parts at their defaults. v4 only widens the parameter block (two pages).
 * v5 (v3.1 second round) appends the sensor calibrations (sensor_cal.h):
 *   flags u8 (bit 0 accelerometer, bit 1 magnetometer), 0 u8,
 *   accel bias x/y/z (g), accel scale x/y/z, mag offset x/y/z (counts),
 *   mag scale x/y/z: twelve IEEE-754 floats, little-endian,
 *   accel residual u16 (ug), mag residual u16 (0.1 permille).
 * v1-v4 copies load with no calibration (identity).
 * v6 widens the parameter block to 128 slots (the calibrations follow it);
 * a v5 copy is moved into the v6 layout when it is read. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "stage_link.h"
#include "pid_archive.h"
#include "stage_params.h"
#include "sensor_cal.h"

enum {
    SETTINGS_MAGIC = 0x31544553u, /* "SET1" */
    SETTINGS_VERSION = 8u,
    SETTINGS_SECTORS = 2u,
    SETTINGS_BASE = PID_ARCHIVE_POWER_BASE - SETTINGS_SECTORS * W25Q128_SECTOR_SIZE,
    SETTINGS_PAYLOAD_V1 = 106u,
    SETTINGS_PAYLOAD_V2 = SETTINGS_PAYLOAD_V1 + 4u,
    /* v3/v4: parameter count, then the slots as signed 16-bit values. */
    SETTINGS_PAYLOAD_V3 = SETTINGS_PAYLOAD_V2 + 2u + 2u * STAGE_PARAM_SLOTS_V3,
    SETTINGS_PAYLOAD_V4 = SETTINGS_PAYLOAD_V2 + 2u + 2u * STAGE_PARAM_SLOTS_V4,
    SETTINGS_CAL_BYTES = 2u + 12u * 4u + 4u,
    SETTINGS_PAYLOAD_V5 = SETTINGS_PAYLOAD_V4 + SETTINGS_CAL_BYTES,
    /* v6: 128 slots; v7 (v3.3-v3.4): 160 slots; v8 (v3.5): 256 slots, calibrations follow. */
    SETTINGS_PAYLOAD_V6 = SETTINGS_PAYLOAD_V2 + 2u + 2u * STAGE_PARAM_SLOTS_V6 + SETTINGS_CAL_BYTES,
    SETTINGS_PAYLOAD_V7 = SETTINGS_PAYLOAD_V2 + 2u + 2u * STAGE_PARAM_SLOTS_V7 + SETTINGS_CAL_BYTES,
    SETTINGS_PARAMS_END = SETTINGS_PAYLOAD_V2 + 2u + 2u * STAGE_PARAM_SLOTS,
    SETTINGS_PAYLOAD = SETTINGS_PARAMS_END + SETTINGS_CAL_BYTES,
    SETTINGS_RECORD = 12u + SETTINGS_PAYLOAD + 4u
};
/* Peripheral preferences. Brightness 0 follows the ambient light sensor (the v1
 * behaviour); 1..3 are fixed low/medium/high. Indicator bit 1: motor LEDs
 * (RGB2/3/4/5). Bits 2 and 4 (former RGB7/RGB8 indicators) are retired: still
 * accepted so stored copies load, ignored. Screen timeout 0..3: 30 s, 60 s,
 * 5 min, always on. */
enum { LED_BRIGHTNESS_AUTO = 0u, LED_BRIGHTNESS_MAX = 3u,
       LED_SHOW_MOTORS = 1u, LED_SHOW_IMU = 2u, LED_SHOW_RECEIVER = 4u, LED_SHOW_ALL = 7u,
       SCREEN_TIMEOUT_DEFAULT = 1u, SCREEN_TIMEOUT_ALWAYS = 3u };
_Static_assert((unsigned)SETTINGS_RECORD <= 3u * (unsigned)W25Q128_PAGE_SIZE, "Three page programs per save");

struct board_settings {
    struct stage_setup setup;
    uint16_t gains[9]; /* roll, pitch, yaw: P, I, D in thousandths */
    bool ch8_stop;
    uint8_t cells;
    uint8_t led_brightness, led_indicators, screen_timeout;
    int16_t param[STAGE_PARAM_COUNT];
    struct sensor_calibration cal; /* v5 */
};

/* Where the running settings came from, reported to the ground station.
 * STORED: the running values match a copy in board Flash. */
enum settings_source { SETTINGS_DEFAULTS, SETTINGS_STORED, SETTINGS_NO_FLASH, SETTINGS_REJECTED };

void board_settings_defaults(struct board_settings *s);
bool board_settings_valid(const struct board_settings *s);
void board_settings_pack(const struct board_settings *s, uint8_t out[SETTINGS_PAYLOAD]);
bool board_settings_unpack(const uint8_t in[SETTINGS_PAYLOAD], struct board_settings *s);

/* Flash task only. load() picks the newest valid copy; read_newest() loads the
 * migrated packed copy into caller-owned payload (1 valid, 0 none, -1 SPI error);
 * save() writes the other sector, reads it back in chunks and only then counts it stored. */
enum settings_source board_settings_load(struct board_settings *s, uint32_t *sequence);
int board_settings_read_newest(uint8_t payload[SETTINGS_PAYLOAD], uint32_t *sequence);
enum flash_result board_settings_save(const uint8_t payload[SETTINGS_PAYLOAD], uint32_t *sequence);
/* CRC-32 of a packed payload: lets the motor task track changes without
 * keeping several payload copies. */
uint32_t board_settings_crc(const uint8_t *bytes, size_t length);

#endif
