#include "gy87.h"
#include "gy86.h"
#include "i2c.h"

enum { QMC_ADDRESS = 0x0d, BMP_ADDRESS = 0x77, BMP_ID = 0x55 };
static struct bmp180_calibration bmp;

uint8_t attitude_mpu_enable_interrupt(void)
{
    /* Bypass stays enabled; INT is an active-high 50 us pulse per sample
     * (LATCH_INT_EN = 0; RM-MPU-6000A INT_PIN_CFG) so a missed read never
     * latches the interrupt line high. */
    if (I2C_WriteByte(MPU6050_ADDRESS, MPU6050_INT_PIN_CFG, 0x02)) return 1;
    return I2C_WriteByte(MPU6050_ADDRESS, 0x38, 1u);
}

enum attitude_mag attitude_mag_init(void)
{
    if (!HMC5883L_Init()) return ATTITUDE_HMC5883L;
    uint8_t id;
    if (I2C_ReadByte(QMC_ADDRESS, 0x0d, &id) || id != 0xffu ||
        I2C_WriteByte(QMC_ADDRESS, 0x0b, 0x01) ||
        I2C_WriteByte(QMC_ADDRESS, 0x0a, 0x00) ||
        I2C_WriteByte(QMC_ADDRESS, 0x09, 0x05)) return ATTITUDE_MAG_NONE;
    return ATTITUDE_QMC5883L; /* 512 OSR, 2 G, 50 Hz, continuous. */
}

uint8_t attitude_mag_read(enum attitude_mag model, int16_t values[3])
{
    if (model == ATTITUDE_HMC5883L) return HMC5883L_ReadMag(values);
    uint8_t status, data[6];
    if (model != ATTITUDE_QMC5883L || I2C_ReadByte(QMC_ADDRESS, 0x06, &status)) return 1u;
    if (!(status & 1u)) return GY86_NOT_READY;
    if (I2C_ReadData(QMC_ADDRESS, 0, data, sizeof data) || (status & 2u)) return 1u;
    for (unsigned axis = 0; axis < 3; ++axis)
        values[axis] = (int16_t)((uint16_t)data[2u * axis + 1u] << 8 | data[2u * axis]);
    return 0;
}

static uint16_t be16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] << 8 | data[1]);
}

enum attitude_baro attitude_baro_init(void)
{
    uint8_t id;
    if (I2C_ReadByte(BMP_ADDRESS, 0xd0, &id) || id != BMP_ID)
        return MS5611_Init() ? ATTITUDE_BARO_NONE : ATTITUDE_MS5611;

    uint8_t data[22];
    if (I2C_ReadData(BMP_ADDRESS, 0xaa, data, sizeof data)) return ATTITUDE_BARO_NONE;
    for (unsigned i = 0; i < sizeof data; i += 2) {
        const uint16_t value = be16(data + i);
        if (value == 0u || value == 0xffffu) return ATTITUDE_BARO_NONE;
    }
    bmp = (struct bmp180_calibration){
        (int16_t)be16(data), (int16_t)be16(data + 2), (int16_t)be16(data + 4),
        be16(data + 6), be16(data + 8), be16(data + 10), (int16_t)be16(data + 12),
        (int16_t)be16(data + 14), (int16_t)be16(data + 16), (int16_t)be16(data + 18),
        (int16_t)be16(data + 20)
    };
    return ATTITUDE_BMP180;
}

bool bmp180_compensate(const struct bmp180_calibration *cal, uint16_t raw_temp,
                       uint32_t raw_pressure, unsigned oss, int32_t *centi_c, int32_t *pascal)
{
    /* Bosch integer compensation (datasheet 3.5) for oversampling oss 0..3.
     * Use signed wide intermediates. */
    if (oss > 3u) return false;
    int64_t x1 = (((int64_t)raw_temp - cal->ac6) * cal->ac5) >> 15;
    const int64_t divisor = x1 + cal->md;
    if (!divisor) return false;
    const int64_t b5 = x1 + (int64_t)cal->mc * 2048 / divisor;
    const int64_t deci_c = (b5 + 8) >> 4;
    if (deci_c < -400 || deci_c > 850) return false;

    const int64_t b6 = b5 - 4000;
    const int64_t square = (b6 * b6) >> 12;
    x1 = (cal->b2 * square) >> 11;
    int64_t x2 = (cal->ac2 * b6) >> 11;
    const int64_t b3 = (((int64_t)cal->ac1 * 4 + x1 + x2) * (1 << oss) + 2) >> 2;
    x1 = (cal->ac3 * b6) >> 13;
    x2 = (cal->b1 * square) >> 16;
    const int64_t x3 = (x1 + x2 + 2) >> 2;
    const int64_t b4 = (cal->ac4 * (x3 + 32768)) >> 15;
    const int64_t b7 = ((int64_t)raw_pressure - b3) * (50000 >> oss);
    if (b4 <= 0 || b7 <= 0) return false;

    int64_t p = b7 < 0x80000000ll ? b7 * 2 / b4 : b7 / b4 * 2;
    if (p > 200000) return false;
    x1 = (p >> 8) * (p >> 8);
    x1 = (x1 * 3038) >> 16;
    x2 = (-7357 * p) >> 16;
    p += (x1 + x2 + 3791) >> 4;
    if (p < 30000 || p > 110000) return false;
    *centi_c = (int32_t)(deci_c * 10);
    *pascal = (int32_t)p;
    return true;
}

uint8_t attitude_baro_step(enum attitude_baro model, struct baro_cycle *cycle,
                          int32_t *temperature, int32_t *pressure)
{
    uint8_t raw[3];
    const enum baro_phase phase = cycle->phase;
    cycle->phase = BARO_IDLE; /* A failed transaction discards this conversion pair. */
    if (model == ATTITUDE_MS5611) return MS5611_ReadData(temperature, pressure);
    if (model != ATTITUDE_BMP180) return 1u;
    if (phase == BARO_IDLE) {
        const bool temperature_due = !cycle->have_temp ||
            (uint32_t)(cycle->now_ms - cycle->temp_ms) >= BMP180_TEMP_PERIOD_MS;
        if (!temperature_due) {
            if (I2C_WriteByte(BMP_ADDRESS, 0xf4, (uint8_t)(0x34u | BMP180_OSS << 6))) return 1u;
            cycle->phase = BARO_WAIT_PRESSURE;
            return GY86_NOT_READY;
        }
        if (I2C_WriteByte(BMP_ADDRESS, 0xf4, 0x2e)) return 1u;
        cycle->phase = BARO_WAIT_TEMP;
        return GY86_NOT_READY;
    }
    if (phase == BARO_WAIT_TEMP) {
        if (I2C_ReadData(BMP_ADDRESS, 0xf6, raw, 2u)) return 1u;
        cycle->raw_temp = be16(raw);
        cycle->have_temp = true; cycle->temp_ms = cycle->now_ms;
        /* Pressure at BMP180_OSS (gy87.h): 0x34 + (oss << 6). */
        if (I2C_WriteByte(BMP_ADDRESS, 0xf4, (uint8_t)(0x34u | BMP180_OSS << 6))) return 1u;
        cycle->phase = BARO_WAIT_PRESSURE;
        return GY86_NOT_READY;
    }
    /* MSB, LSB, XLSB: UP = (MSB << 16 | LSB << 8 | XLSB) >> (8 - oss). */
    if (I2C_ReadData(BMP_ADDRESS, 0xf6, raw, 3u)) return 1u;
    const uint32_t up = ((uint32_t)raw[0] << 16 | (uint32_t)raw[1] << 8 | raw[2]) >> (8u - BMP180_OSS);
    return bmp180_compensate(&bmp, cycle->raw_temp, up, BMP180_OSS, temperature, pressure) ? 0u : 1u;
}
