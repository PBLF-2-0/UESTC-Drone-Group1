#ifndef GY86_DRIVER_H
#define GY86_DRIVER_H

#include "stm32f10x.h"

// 函数声明
void GY86_Init_Hardware(void);
uint8_t GY86_Init_Sensors(void);
uint8_t GY86_Read_All_Sensors(void);
void GY86_Print_Data(void);

// 获取传感器数据的函数
int16_t GY86_Get_Accel_X(void);
int16_t GY86_Get_Accel_Y(void);
int16_t GY86_Get_Accel_Z(void);
int16_t GY86_Get_Gyro_X(void);
int16_t GY86_Get_Gyro_Y(void);
int16_t GY86_Get_Gyro_Z(void);
int16_t GY86_Get_Mag_X(void);
int16_t GY86_Get_Mag_Y(void);
int16_t GY86_Get_Mag_Z(void);
int16_t GY86_Get_Temperature(void);

#endif