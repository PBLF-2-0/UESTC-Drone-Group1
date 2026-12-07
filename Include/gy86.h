//gy86.h
#ifndef GY86_H
#define GY86_H

#include <stdint.h>
#include <stdbool.h>
/* 原返回约定保持0成功、非0失败；细分值供集成任务诊断与重试。 */
#define GY86_NOT_READY 2u
/* Gyro full scale (GYRO_CONFIG FS_SEL, MPU-6000/6050 register map 4.19):
 * 3 = +-2000 deg/s, 16.4 LSB per deg/s. At FS_SEL 1 (+-500 deg/s, 65.5 LSB)
 * a tumble clipped at 8.7 rad/s below the 10 rad/s tumble threshold. Legacy
 * records taken at FS_SEL 1 keep their own scale (gyro_trace.h); PID archive
 * rows and flight records store deg/s. */
#define MPU6050_GYRO_FS_SEL 3u
#define MPU6050_GYRO_LSB_PER_DPS 16.4f
#define MPU6050_GYRO_LSB_PER_DPS_FS500 65.5f
/* 加速度计量程：ACCEL_CONFIG 的 AFS_SEL = 2（gy86.c 写 0x10，寄存器手册 4.5），
 * ±8 g，每 g 4096 LSB。写成整数，既能当计数门限用；做换算时用浮点除
 * （1.0f / MPU6050_ACCEL_LSB_PER_G），不要整数除。 */
#define MPU6050_ACCEL_LSB_PER_G 4096

// 传感器地址定义
#define MPU6050_ADDRESS         0x68
#define HMC5883L_ADDRESS        0x1E
#define MS5611_ADDRESS          0x77

// MPU6050寄存器定义
#define MPU6050_WHO_AM_I        0x75
#define MPU6050_PWR_MGMT_1      0x6B
#define MPU6050_CONFIG          0x1A
#define MPU6050_GYRO_CONFIG     0x1B
#define MPU6050_ACCEL_CONFIG    0x1C
#define MPU6050_INT_PIN_CFG     0x37
#define MPU6050_INT_STATUS      0x3A
#define MPU6050_ACCEL_XOUT_H    0x3B

// HMC5883L寄存器定义
#define HMC5883L_CONFIG_A       0x00
#define HMC5883L_CONFIG_B       0x01
#define HMC5883L_MODE           0x02
#define HMC5883L_DATA_X_MSB     0x03

// MS5611寄存器定义
#define MS5611_RESET            0x1E
#define MS5611_CONV_D1          0x40
#define MS5611_CONV_D2          0x50
#define MS5611_ADC_READ         0x00

// 传感器数据结构体
typedef struct {
    int16_t accel_x, accel_y, accel_z;//3轴加速度计  
    int16_t gyro_x, gyro_y, gyro_z; //3轴陀螺仪 
    int16_t mag_x, mag_y, mag_z; //三轴磁力
    int32_t temperature; //温度传感器
    int32_t pressure; //气压
} GY86_Data;

uint8_t MPU6050_Init(void);
/* The whole configuration again, without the device reset and its 100 ms
 * wait: in-flight recovery after failed reads. */
uint8_t MPU6050_Reconfigure(void);
/* The same, first reading PWR_MGMT_1: its reset value 0x40 (SLEEP) means the
 * chip lost power and restarted since it was configured; *was_reset tells. */
uint8_t MPU6050_ReconfigureReport(uint8_t *was_reset);
/* TEMP_OUT of the last sample read:
 * deg C = raw / 340 + 36.53 (RM-MPU-6000A 4.18). */
int16_t MPU6050_TemperatureRaw(void);
uint8_t MPU6050_ReadAccelGyro(int16_t* accel, int16_t* gyro);
/* Use after a data-ready edge. The status byte still gates publication. */
uint8_t MPU6050_ReadAccelGyroOnReady(int16_t* accel, int16_t* gyro);
uint8_t MPU6050_EnableBypass(void);

uint8_t HMC5883L_Init(void);
uint8_t HMC5883L_ReadMag(int16_t* mag);

uint8_t MS5611_Init(void);
uint8_t MS5611_ReadData(int32_t* temperature, int32_t* pressure);

uint8_t GY86_Init(void);
uint8_t GY86_ReadAll(GY86_Data* data);


uint8_t ms5611_crc4(const uint16_t prom[8]);
bool ms5611_compensate(const uint16_t prom[8], uint32_t d1, uint32_t d2,
                       int32_t *temperature, int32_t *pressure);

#endif
