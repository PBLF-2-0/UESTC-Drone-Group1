#ifndef MICROTIME_H
#define MICROTIME_H
#include <stdbool.h>
#include <stdint.h>
void microtime_init(void);
uint32_t microtime_cycles(void);
bool microtime_delay_us(uint32_t us);
#endif
