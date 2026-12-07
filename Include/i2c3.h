#ifndef I2C3_H
#define I2C3_H

#include "sensor_bus.h"

enum { I2C3_MAX_PAYLOAD = 64 };

/* OLED I2C3 bus: PA8/SCL, PC9/SDA. One task owns the bus. */
void i2c3_init(void);
enum bus_result i2c3_write(uint8_t address, uint8_t control,
                           const uint8_t *data, size_t length);

#endif
