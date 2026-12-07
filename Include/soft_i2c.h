#ifndef SOFT_I2C_H
#define SOFT_I2C_H
/* Legacy API names wrapping hardware I2C1 on PB8/PB9. */
#include "hw_i2c.h"
void soft_i2c_init(void);
enum bus_result soft_i2c_recover(void);
enum bus_result soft_i2c_transfer(void *, uint8_t, const uint8_t *, size_t, uint8_t *, size_t);
#endif
