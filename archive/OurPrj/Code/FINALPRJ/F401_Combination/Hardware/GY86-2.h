#ifndef _GY862_H
#define _GY862_H

#include "stm32f4xx.h"
#include "delay.h"
#include "I2C2.h"
#include <stdint.h>
#include <stdbool.h>

// 传感器地址
#define MPU6050_ADDR     0x68
#define HMC5883L_ADDR    0x1E
#define MS5611_ADDR      0x77

// MPU6050寄存器地址
#define MPU6050_WHO_AM_I     0x75
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_SMPLRT_DIV   0x19
#define MPU6050_CONFIG       0x1A
#define MPU6050_GYRO_CONFIG  0x1B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_INT_ENABLE   0x38
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_TEMP_OUT_H   0x41
#define MPU6050_GYRO_XOUT_H  0x43

// HMC5883L寄存器地址
#define HMC5883L_CONFIG_A    0x00
#define HMC5883L_CONFIG_B    0x01
#define HMC5883L_MODE        0x02
#define HMC5883L_DATA_X_MSB  0x03
#define HMC5883L_DATA_X_LSB  0x04
#define HMC5883L_DATA_Z_MSB  0x05
#define HMC5883L_DATA_Z_LSB  0x06
#define HMC5883L_DATA_Y_MSB  0x07
#define HMC5883L_DATA_Y_LSB  0x08

// 传感器数据结构
typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temperature;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} MPU6050_Data;

typedef struct {
    int16_t mag_x;
    int16_t mag_y;
    int16_t mag_z;
} HMC5883L_Data;

typedef struct {
    MPU6050_Data mpu6050;
    HMC5883L_Data hmc5883l;
    float accel_magnitude;
    bool sensors_ready;
} GY86_Data;

// 函数声明
void GY86_Init(void);
bool GY86_CheckConnection(void);
void GY86_ReadAll(GY86_Data* data);
void GY86_ProcessData(GY86_Data* data);


#endif
