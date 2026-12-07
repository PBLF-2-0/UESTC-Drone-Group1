#ifndef SPI3_FLASH_BUS_H
#define SPI3_FLASH_BUS_H

#include <stdbool.h>
#include <stdint.h>

void spi3_flash_init(void);
void spi3_flash_select(void);
bool spi3_flash_exchange(uint8_t output, uint8_t *input);
bool spi3_flash_release(void);

#endif
