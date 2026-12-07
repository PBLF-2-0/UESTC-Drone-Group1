#include "attitude.h"
#include "board.h"
#include "gy86.h"

/* Six-axis Madgwick attitude filter with gravity residual and Jacobian. */
static const float degrees_to_radians = 0.01745329252f;
static const float feedback = 0.06f;
static const float feedback_floor = 0.025f;

static float root(float value)
{
#if defined(__GNUC__)
    return __builtin_sqrtf(value);
#else
    extern float sqrtf(float);
    return sqrtf(value);
#endif
}

static float absolute(float value) { return value < 0.0f ? -value : value; }
static int delta(int16_t a, int16_t b) { return (int)a - (int)b; }

/* Static gyro bias window, in sensor counts at the configured full scale
 * (16.4 LSB per deg/s): every axis within 3 deg/s (49), and no axis moving
 * more than 1 deg/s (16) or the gravity more than 0.03 g (123 counts at 4096
 * per g) from the first sample. The same physical limits as at +-500 deg/s
 * (196 and 66 counts there). */
enum { BIAS_RATE_LIMIT = 49, BIAS_RATE_STEP = 16, BIAS_GRAVITY_STEP = 123 };

/* 静止时持续更新陀螺零偏（补偿温漂）：
 * 上电首次标定完成后，调用方置 bias_track（电机停转、未处于实控）时，
 * 每累计满一个满足静止判据的窗口（100 样本，250 Hz 下 0.4 s），且机身近乎水平
 * （z 轴重力 >= 0.9 g，倾角约 25° 以内），即向窗口均值做限幅一阶低通更新：
 *   - 时间常数 10 s（每窗增益 0.04）；
 *   - 速率上限 0.5 °/s 每分钟（每窗 0.0033 °/s）。
 * 窗内任一样本不静止、间隔超过 0.1 s 或 bias_track 变为假时作废整窗。 */
enum { BIAS_UPRIGHT = MPU6050_ACCEL_LSB_PER_G * 9 / 10 };
static const float track_gain = (ATTITUDE_BIAS_SAMPLES / 250.0f) / 10.0f;
static const float track_step = (0.5f / 60.0f) * (ATTITUDE_BIAS_SAMPLES / 250.0f) *
                                MPU6050_GYRO_LSB_PER_DPS;

static void estimate_bias(struct attitude_filter *f, const int16_t accel[3],
                          const int16_t gyro[3], float accel_norm2)
{
    if (accel_norm2 < 0.81f || accel_norm2 > 1.21f ||
        (f->bias_ready && (!f->bias_track || accel[2] < BIAS_UPRIGHT))) {
        f->bias_count = 0;
        return;
    }
    for (unsigned i = 0; i < 3; ++i) {
        const int gravity_change = delta(accel[i], f->gravity_reference[i]);
        const int rate_change = delta(gyro[i], f->rate_reference[i]);
        if (gyro[i] < -BIAS_RATE_LIMIT || gyro[i] > BIAS_RATE_LIMIT ||
            (f->bias_count && (gravity_change < -BIAS_GRAVITY_STEP || gravity_change > BIAS_GRAVITY_STEP ||
                               rate_change < -BIAS_RATE_STEP || rate_change > BIAS_RATE_STEP))) {
            f->bias_count = 0;
            return;
        }
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (f->bias_count == 0) {
            f->gravity_reference[i] = accel[i];
            f->rate_reference[i] = gyro[i];
            f->bias_sum[i] = 0;
            f->gravity_sum[i] = 0;
        }
        f->bias_sum[i] += gyro[i];
        f->gravity_sum[i] += accel[i];
    }
    if (++f->bias_count < ATTITUDE_BIAS_SAMPLES) return;
    f->bias_count = 0; /* gravity_sum 留到下个样本，供首窗对重力 */
    for (unsigned i = 0; i < 3; ++i) {
        const float mean = f->bias_sum[i] * (1.0f / ATTITUDE_BIAS_SAMPLES);
        float step = (mean - f->gyro_bias[i]) * track_gain;
        if (step > track_step) step = track_step;
        if (step < -track_step) step = -track_step;
        f->gyro_bias[i] = f->bias_ready ? f->gyro_bias[i] + step : mean;
    }
    f->bias_ready = true;
}

static void half_angle(float cosine, float sine, float *c, float *s)
{
    /* Use the larger half-angle term as the divisor near a half turn. */
    if (cosine >= 0.0f) {
        *c = root(0.5f * (1.0f + cosine));
        *s = 0.5f * sine / *c;
    } else {
        *s = root(0.5f * (1.0f - cosine));
        if (sine < 0.0f) *s = -*s;
        *c = 0.5f * sine / *s;
    }
}

static bool align_to_gravity(float q[4], float ax, float ay, float az, bool keep_yaw)
{
    const float n2 = ax * ax + ay * ay + az * az;
    if (n2 < 0.64f || n2 > 1.44f) return false;
    const float yz = root(ay * ay + az * az);
    const float inv = 1.0f / root(n2);
    const float cp = root(0.5f * (1.0f + yz * inv));
    const float sp = -0.5f * ax * inv / cp;
    float cr = 1.0f, sr = 0.0f;
    if (yz > 1.0e-6f) half_angle(az / yz, ay / yz, &cr, &sr);
    float cy = 1.0f, sy = 0.0f;
    if (keep_yaw) {
        const float east = 2.0f * (q[0] * q[3] + q[1] * q[2]);
        const float north = 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]);
        const float horizontal = root(north * north + east * east);
        if (horizontal > 1.0e-4f) half_angle(north / horizontal, east / horizontal, &cy, &sy);
    }
    const float w = cr * cp, x = sr * cp, y = cr * sp, z = -sr * sp;
    q[0] = cy * w - sy * z; q[1] = cy * x - sy * y;
    q[2] = cy * y + sy * x; q[3] = cy * z + sy * w;
    return true;
}

static bool integrate(struct attitude_filter *f, const int16_t gyro[3],
                      float ax, float ay, float az, float accel_norm2, float dt)
{
    const float w = f->q[0], x = f->q[1], y = f->q[2], z = f->q[3];
    const float scale = dt * (0.5f * degrees_to_radians / MPU6050_GYRO_LSB_PER_DPS);
    const float gx = (gyro[0] - f->gyro_bias[0]) * scale;
    const float gy = (gyro[1] - f->gyro_bias[1]) * scale;
    const float gz = (gyro[2] - f->gyro_bias[2]) * scale;
    const float r2 = gx * gx + gy * gy + gz * gz;
    /* Fourth-order cosine and sinc approximate the small rotation increment. */
    const float scalar = 1.0f + r2 * (-0.5f + r2 * (1.0f / 24.0f));
    const float vector = 1.0f + r2 * (-1.0f / 6.0f + r2 * (1.0f / 120.0f));
    float nw = scalar * w + vector * (-x * gx - y * gy - z * gz);
    float nx = scalar * x + vector * ( w * gx + y * gz - z * gy);
    float ny = scalar * y + vector * ( w * gy - x * gz + z * gx);
    float nz = scalar * z + vector * ( w * gz + x * gy - y * gx);

    const float trust = 1.0f - absolute(accel_norm2 - 1.0f) * (1.0f / 0.44f);
    if (trust > 0.0f) {
        const float inv = 1.0f / root(accel_norm2);
        /* Gravity belongs to the current sample. Compare it with the pose
         * after gyro prediction so intentional motion is not fed back twice. */
        const float e0 = 2.0f * (nx * nz - nw * ny) - ax * inv;
        const float e1 = 2.0f * (nw * nx + ny * nz) - ay * inv;
        const float e2 = 1.0f - 2.0f * (nx * nx + ny * ny) - az * inv;
        const float sw = -ny * e0 + nx * e1;
        const float sx = nz * e0 + nw * e1 - 2.0f * nx * e2;
        const float sy = -nw * e0 + nz * e1 - 2.0f * ny * e2;
        const float sz = nx * e0 + ny * e1;
        const float gradient2 = sw * sw + sx * sx + sy * sy + sz * sz;
        /* Small residuals get proportional correction, avoiding limit-cycle
         * jitter and a square root for near-stationary samples. */
        const float inv_gradient = gradient2 > feedback_floor * feedback_floor
            ? 1.0f / root(gradient2) : 1.0f / feedback_floor;
        const float step = feedback * dt * trust * inv_gradient;
        nw -= step * sw; nx -= step * sx;
        ny -= step * sy; nz -= step * sz;
    }
    const float n2 = nw * nw + nx * nx + ny * ny + nz * nz;
    if (!(n2 > 0.25f && n2 < 4.0f)) return false;
    const float inv = 1.0f / root(n2);
    f->q[0] = nw * inv; f->q[1] = nx * inv;
    f->q[2] = ny * inv; f->q[3] = nz * inv;
    return true;
}

static bool cal_on;
static float cal_bias[3], cal_scale[3] = {1.0f, 1.0f, 1.0f};

void attitude_accel_calibration(bool on, const float bias_g[3], const float scale[3])
{
    cal_on = on;
    for (unsigned i = 0; i < 3; ++i) {
        cal_bias[i] = on ? bias_g[i] * MPU6050_ACCEL_LSB_PER_G : 0.0f;
        cal_scale[i] = on ? scale[i] : 1.0f;
    }
}

static int16_t calibrated(int16_t raw, unsigned axis)
{
    const float v = ((float)raw - cal_bias[axis]) * cal_scale[axis];
    return (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : (int)(v + (v >= 0.0f ? 0.5f : -0.5f)));
}

/* IMU gap bridging: failed reads in flight leave the filter state intact
 * (q and gyro bias kept). When samples resume within ATTITUDE_BRIDGE_MS,
 * rotation across the gap is integrated via trapezoidal steps (<= 4 ms)
 * instead of re-aligning to accelerometer. Longer gaps or uncalibrated bias
 * fall back to gravity alignment. */
enum { ATTITUDE_BRIDGE_MS = 300u, ATTITUDE_BRIDGE_STEP_MS = 4u };
static bool bridge(struct attitude_filter *f, const int16_t gyro[3], float ax, float ay, float az,
                   float accel_norm2, uint32_t elapsed)
{
    const uint32_t step = BOARD_CPU_HZ / 1000u * ATTITUDE_BRIDGE_STEP_MS;
    const unsigned n = (unsigned)((elapsed + step - 1u) / step);
    int16_t mean[3];
    for (unsigned i = 0; i < 3; ++i) mean[i] = (int16_t)(((int32_t)f->last_gyro[i] + gyro[i]) / 2);
    const float dt = elapsed * (1.0f / BOARD_CPU_HZ) / (float)n;
    for (unsigned k = 0; k < n; ++k)
        if (!integrate(f, mean, ax, ay, az, accel_norm2, dt)) return false;
    return true;
}

void attitude_update(struct attitude_filter *f, const int16_t raw_accel[3],
                     const int16_t gyro[3], uint32_t cycles, struct attitude_sample *sample)
{
    int16_t accel[3];
    for (unsigned i = 0; i < 3; ++i) accel[i] = cal_on ? calibrated(raw_accel[i], i) : raw_accel[i];
    const uint32_t elapsed = cycles - f->last_cycles;
    if (f->valid && elapsed < BOARD_CPU_HZ / 1000u) return; /* Duplicate or implausible interval. */
    f->last_cycles = cycles;
    const float ax = accel[0] * (1.0f / MPU6050_ACCEL_LSB_PER_G);
    const float ay = accel[1] * (1.0f / MPU6050_ACCEL_LSB_PER_G);
    const float az = accel[2] * (1.0f / MPU6050_ACCEL_LSB_PER_G);
    const float norm2 = ax * ax + ay * ay + az * az;
    const bool gap = elapsed > BOARD_CPU_HZ / 10u;
    const bool bridged = f->valid && f->bias_ready && elapsed > BOARD_CPU_HZ / 50u &&
                         elapsed <= BOARD_CPU_HZ / 1000u * ATTITUDE_BRIDGE_MS;
    if (gap) f->bias_count = 0; /* 静止窗口不跨过采样断档 */
    const bool was_calibrated = f->bias_ready;
    estimate_bias(f, accel, gyro, norm2);
    if (!was_calibrated && f->bias_ready) {
        /* Establish relative heading at the end of the verified static window. */
        const float mean = 1.0f / ((float)MPU6050_ACCEL_LSB_PER_G * ATTITUDE_BIAS_SAMPLES);
        f->valid = align_to_gravity(f->q, f->gravity_sum[0] * mean,
                                    f->gravity_sum[1] * mean, f->gravity_sum[2] * mean, false);
    } else if (bridged) {
        f->valid = bridge(f, gyro, ax, ay, az, norm2, elapsed);
    } else if (!f->valid || gap) {
        f->valid = align_to_gravity(f->q, ax, ay, az, f->valid);
    } else {
        f->valid = integrate(f, gyro, ax, ay, az, norm2, elapsed * (1.0f / BOARD_CPU_HZ));
    }
    for (unsigned i = 0; i < 3; ++i) f->last_gyro[i] = gyro[i];
    sample->valid = f->valid;
    sample->bias_ready = f->bias_ready;
    for (unsigned i = 0; i < 4; ++i) {
        const float scaled = f->valid ? f->q[i] * ATTITUDE_Q14_ONE : 0.0f;
        sample->q[i] = (int16_t)(scaled + (scaled >= 0.0f ? 0.5f : -0.5f));
    }
}
