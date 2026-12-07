#ifndef IMU_RATE_H
#define IMU_RATE_H
/* Control-path IMU rate. v2.6 used 100 Hz because each 14-byte MPU6050 read at
 * 80 kHz I2C busy-waited about 2 ms; v2.5 measured 85-92 % idle CPU at 200 Hz.
 * v2.7 reads at 400 kHz (about 0.4 ms) and samples at 250 Hz by default, which
 * keeps the I2C+fusion load near the v2.6 figure while cutting sample delay
 * from 10 ms to 4 ms. 250 Hz also keeps every millisecond-tick interval check
 * (>= 2 ms, <= PID_POWER_IMU_MAX_AGE_MS) valid. Override with -DIMU_RATE_HZ=100
 * for the v2.6-timing fallback image. */
#ifndef IMU_RATE_HZ
#define IMU_RATE_HZ 250u
#endif
#if IMU_RATE_HZ != 100u && IMU_RATE_HZ != 250u
#error "IMU_RATE_HZ must be 100 or 250"
#endif
/* MPU6050 with DLPF enabled: rate = 1 kHz / (1 + SMPLRT_DIV). */
#define IMU_SAMPLE_DIV (1000u / IMU_RATE_HZ - 1u)
#define IMU_PERIOD_MS (1000u / IMU_RATE_HZ)
#endif
