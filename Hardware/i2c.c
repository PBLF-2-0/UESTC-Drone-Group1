// i2c.c：使用 PB8/PB9 硬件 I2C1 提供寄存器读写接口。
#include "i2c.h"
#include "hw_i2c.h"
void GY86_I2C_Init(void) { hw_i2c_init(); }
uint8_t I2C_WriteData(uint8_t address, uint8_t reg, uint8_t *data, uint8_t len)
{
    uint8_t packet[32];
    if (len > 31 || (len && !data)) return BUS_ARGUMENT;
    packet[0] = reg;
    for (unsigned i=0; i<len; ++i) packet[i+1]=data[i];
    return (uint8_t)hw_i2c_transfer(address,packet,len+1u,0,0);
}
uint8_t I2C_ReadData(uint8_t address, uint8_t reg, uint8_t *data, uint8_t len)
{
    if (!len || !data) return BUS_ARGUMENT;
    return (uint8_t)hw_i2c_transfer(address,&reg,1,data,len);
}
uint8_t I2C_WriteByte(uint8_t address, uint8_t reg, uint8_t data)
{ return I2C_WriteData(address,reg,&data,1); }
uint8_t I2C_ReadByte(uint8_t address, uint8_t reg, uint8_t *data)
{ return I2C_ReadData(address,reg,data,1); }
uint8_t I2C_WriteCommand(uint8_t address, uint8_t command)
{ return (uint8_t)hw_i2c_transfer(address,&command,1,0,0); }
