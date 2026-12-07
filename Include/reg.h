#ifndef REG_H
#define REG_H
#include <stdint.h>
#define MMIO32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define MMIO8(a) (*(volatile uint8_t *)(uintptr_t)(a))
#endif
