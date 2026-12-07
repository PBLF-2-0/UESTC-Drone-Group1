#ifndef I2C1_IO_H
#define I2C1_IO_H
#include "reg.h"
/* Inline MMIO register access helpers for I2C1. */
static inline uint32_t i2c1_read(uintptr_t address) { return MMIO32(address); }
static inline void i2c1_write(uintptr_t address, uint32_t value) { MMIO32(address)=value; }
#endif
