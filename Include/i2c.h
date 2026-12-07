//i2c.h
#ifndef I2C_H
#define I2C_H

#include <stdint.h>

#define I2C_TIMEOUT 1000

void GY86_I2C_Init(void);
uint8_t I2C_WriteData(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint8_t len);
uint8_t I2C_ReadData(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint8_t len);
uint8_t I2C_WriteByte(uint8_t devAddr, uint8_t regAddr, uint8_t data);
uint8_t I2C_ReadByte(uint8_t devAddr, uint8_t regAddr, uint8_t *data);

/* MS5611 等命令型设备：只发送命令字，不附加伪数据字节。 */
uint8_t I2C_WriteCommand(uint8_t devAddr, uint8_t command);

#endif
