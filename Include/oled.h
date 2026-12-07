#ifndef OLED_H
#define OLED_H

#include <stdbool.h>
#include "sensor_bus.h"

enum { OLED_WIDTH = 128, OLED_HEIGHT = 32, OLED_PAGE_HEIGHT = 8,
       OLED_PAGES = OLED_HEIGHT / OLED_PAGE_HEIGHT, OLED_ACTIVE_MS = 60000u };

struct oled_frame {
    /* Column x in page y/8 stores row y in bit y%8. */
    uint8_t page[OLED_PAGES][OLED_WIDTH];
};

/* Call from the one task that owns I2C3. */
enum bus_result oled_init(void);
enum bus_result oled_sleep(void);
uint32_t oled_active_remaining(uint32_t now, uint32_t last_activity);
/* Same with a chosen active time; 0 keeps the screen on (returns UINT32_MAX). */
uint32_t oled_active_remaining_for(uint32_t now, uint32_t last_activity, uint32_t active_ms);
void oled_draw_text(struct oled_frame *frame, unsigned x, unsigned page,
                    unsigned scale, const char *text);
void oled_set_frame(const struct oled_frame *frame);
enum bus_result oled_flush(unsigned *pages_written);

#endif
