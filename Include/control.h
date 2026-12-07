#ifndef CONTROL_H
#define CONTROL_H
#include <stdbool.h>
#include <stdint.h>
enum led_mode { LED_BLINK = 0, LED_ON = 1, LED_OFF = 2 };
enum { BUTTON_SAMPLE_MS = 5, BUTTON_DEBOUNCE_SAMPLES = 6, BLINK_HALF_MS = 500 };
struct button_filter { bool stable; bool candidate; uint8_t samples; };
/* Initially released: a button held at boot becomes one press after debounce. */
bool button_sample(struct button_filter *filter, bool pressed);
enum led_mode led_next_mode(enum led_mode mode);
#endif
