#ifndef ATTITUDE_H
#define ATTITUDE_H
#include <stdbool.h>
#include <stdint.h>

enum { ATTITUDE_Q14_ONE = 16384, ATTITUDE_BIAS_SAMPLES = 100 };

struct attitude_filter {
    float q[4];
    float gyro_bias[3];
    int32_t bias_sum[3], gravity_sum[3];
    int16_t gravity_reference[3], rate_reference[3];
    int16_t last_gyro[3]; /* previous raw rate: bridges an IMU gap (attitude.c) */
    uint32_t last_cycles;
    unsigned bias_count;
    bool valid, bias_ready;
    /* 调用方每个样本前写：真 = 电机不可能转、不在实控，静止时允许慢速更新
     * 陀螺零偏（见 attitude.c）；假 = 只保持。清零即为假。 */
    bool bias_track;
};

struct attitude_sample {
    int16_t q[4]; /* WXYZ Q14, body-to-world rotation. */
    bool valid, bias_ready;
};

/* Samples use the board's +/-8 g and +/-2000 deg/s MPU6050 configuration
 * (16.4 LSB per deg/s, gy86.h MPU6050_GYRO_LSB_PER_DPS).
 * Pass the existing DWT timestamp after each successful fresh sensor read.
 */
void attitude_update(struct attitude_filter *filter, const int16_t accel[3],
                     const int16_t gyro[3], uint32_t cycles, struct attitude_sample *sample);
/* v3.1 accelerometer calibration (ACAL, sensor_cal.h): every later sample is
 * corrected to (raw / 4096 - bias) * scale g before the filter uses it.
 * on = false restores the raw samples. Call from the task that calls
 * attitude_update. */
void attitude_accel_calibration(bool on, const float bias_g[3], const float scale[3]);

#endif
