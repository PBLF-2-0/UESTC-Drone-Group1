#ifndef APP_H
#define APP_H
#include <stdint.h>
struct app_observation {
    uint32_t magic;
    uint32_t button_samples;
    uint32_t button_presses;
    uint32_t mode_changes;
    uint32_t led_transitions;
    uint32_t mode;
    uint32_t led_on;
    uint32_t last_change_tick;
    uint32_t error;
    uint32_t fault_cfsr;
    uint32_t fault_hfsr;
};
extern volatile struct app_observation g_app;
/* LED-only profile: -1 = physical B1; 0/1 = debugger input injection.
 * Not defined or used by the integrated or motor profiles. */
extern volatile int32_t g_test_button_override;
void app_panic(uint32_t code) __attribute__((noreturn));
#endif
