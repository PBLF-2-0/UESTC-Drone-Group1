#ifndef GY87_H
#define GY87_H
#include <stdbool.h>
#include <stdint.h>

enum attitude_mag { ATTITUDE_MAG_NONE, ATTITUDE_HMC5883L, ATTITUDE_QMC5883L };
enum attitude_baro { ATTITUDE_BARO_NONE, ATTITUDE_MS5611, ATTITUDE_BMP180 };

enum attitude_mag attitude_mag_init(void);
uint8_t attitude_mag_read(enum attitude_mag model, int16_t values[3]);
enum attitude_baro attitude_baro_init(void);
enum baro_phase { BARO_IDLE, BARO_WAIT_TEMP, BARO_WAIT_PRESSURE };
/* BMP180 pressure oversampling (datasheet BST-BMP180-DS000 table 3):
 * OSS 0: 4.5 ms, 0.06 hPa RMS (about 0.5 m); OSS 3: 25.5 ms, 0.03 hPa
 * (about 0.25 m, half the noise). Early ArduPilot (AP_Baro_BMP085) ran OSS 3.
 * The sensor task starts a temperature + pressure pair once per 50 ms
 * SENSOR_PERIOD_MS pass: 6 + 27 = 33 ms fits at 20 Hz. The waits are counted
 * from the millisecond tick, so 27 covers 25.5 ms with a tick of jitter. */
enum { BMP180_OSS = 3u, BMP180_CONVERSION_MS = 6u, BMP180_PRESSURE_MS = 27u };
/* Temperature once a second, pressure back to back
 * (BST-BMP180-DS000 3.3: temperature changes slowly, one measurement a second
 * serves the pressures after it): about 1000 / (27 + 1) = 35 pressures a
 * second instead of 20. The caller sets now_ms before each step. */
enum { BMP180_TEMP_PERIOD_MS = 1000u };
struct baro_cycle { enum baro_phase phase; uint16_t raw_temp; bool have_temp; uint32_t now_ms, temp_ms; };
/* On NOT_READY wait a full conversion interval after return before stepping:
 * BMP180_CONVERSION_MS for the temperature (phase BARO_WAIT_TEMP), and
 * BMP180_PRESSURE_MS for the pressure (phase BARO_WAIT_PRESSURE). */
uint8_t attitude_baro_step(enum attitude_baro model, struct baro_cycle *cycle,
                          int32_t *temperature, int32_t *pressure);
uint8_t attitude_mpu_enable_interrupt(void);

struct bmp180_calibration {
    int16_t ac1, ac2, ac3;
    uint16_t ac4, ac5, ac6;
    int16_t b1, b2, mb, mc, md;
};
/* raw_pressure: the up-to-19-bit UP of the datasheet, already shifted by
 * 8 - oss. oss: the oversampling it was taken with (0..3). */
bool bmp180_compensate(const struct bmp180_calibration *cal, uint16_t raw_temp,
                       uint32_t raw_pressure, unsigned oss, int32_t *centi_c, int32_t *pascal);
#endif
