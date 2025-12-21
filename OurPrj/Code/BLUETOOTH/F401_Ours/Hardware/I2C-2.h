#ifndef _I2C2_H
#define _I2C2_H

#include "stm32f4xx.h"
#include "delay.h"

//超时声明
#define I2C_TIMEOUT             200

// 函数声明
void I2C3_Init(void);
void I2C_WriteByte(uint8_t dev_addr, uint8_t reg_addr, uint8_t data);
void I2C_ReadBytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *buffer, uint8_t count);

// 内部函数声明
static void I2C_Delay(void);
static void SDA_IN(void);
static void SDA_OUT(void);
static void I2C_Start(void);
static void I2C_Stop(void);
static uint8_t I2C_Wait_Ack(void);
static void I2C_Ack(void);
static void I2C_NAck(void);
static void I2C_Send_Byte(uint8_t data);
static uint8_t I2C_Read_Byte(uint8_t ack);

#endif // I2C-2_H