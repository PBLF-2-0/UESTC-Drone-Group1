#ifndef BOARD_BENCH_H
#define BOARD_BENCH_H

#include <stdbool.h>
#include <stdint.h>
#include "esc_power.h"

/* Written explicitly by the debugger. USART2 does not accept actuator commands. */
#define BOARD_RGB_TEST_REQUEST   0x52474231u
#define BOARD_RGB_CLEAR_REQUEST  0x52474230u
#define BOARD_BUZZER_REQUEST     0x425a3031u

enum board_rgb_result { BOARD_RGB_IDLE, BOARD_RGB_SENDING, BOARD_RGB_OK, BOARD_RGB_ERROR };
enum board_buzzer_state { BOARD_BUZZER_IDLE, BOARD_BUZZER_RUNNING, BOARD_BUZZER_DONE };

struct board_bench_observation {
    uint32_t rgb_request, buzzer_request;
    uint32_t cycles, rgb_result, rgb_frames, buzzer_state, vcp_replies, task_error;
    uint32_t light_adc, rgb_level;
    uint32_t keys, rgb_pattern, rgb_dim;
    uint32_t rgb7_color, rgb8_color; /* 0xRRGGBB commanded in the last DMA frame. */
    uint32_t motor_rgb[4];
    uint32_t rgb_errors, vcp_errors;
};

extern volatile struct board_bench_observation g_board_bench;

void board_bench_init(void);
void board_bench_poll(void);
/* Hands the LEDs to the flight firmware: motor LEDs show output throttle;
 * RGB7/RGB8 are released (dark except in the LED test). */
void board_bench_leds_enable(void);
void board_bench_motor_throttle(uint8_t mask, uint16_t throttle);
/* v3.1: motor LEDs show a flight status (enum ui_light, status_ui.h) instead
 * of the throttle; UI_LIGHT_THROTTLE (0) returns to the throttle colour. */
void board_bench_motor_light(uint8_t light);
/* v3.5 Step 8 Lift off: top-right dual status LEDs (RGB7 craft pre-arm, RGB8
 * SWD switch; enum ui_lamp in status_ui.h). UI_LAMP_OFF keeps them dark. */
void board_bench_status_lights(uint8_t rgb7_lamp, uint8_t rgb8_lamp);
/* v3.5: inner-left link LEDs (RGB1 = led 0 SBUS RX, RGB6 = led 5 HC-05 BT;
 * enum ui_lamp in status_ui.h). Default UI_LAMP_OFF keeps them dark. */
void board_bench_link_lights(uint8_t rgb1_lamp, uint8_t rgb6_lamp);
/* Operator preferences (board_settings.h): brightness 0 auto from the light
 * sensor, 1..3 fixed; indicator bit 1 motor LEDs (bits 2 and 4 are retired). */
void board_bench_led_config(uint8_t brightness, uint8_t indicators);
/* All eight LEDs in one colour for three seconds: 1 red, 2 green, 3 blue; 0 ends. */
void board_bench_led_test(uint8_t colour, uint32_t now);
uint8_t board_bench_led_testing(void);
/* Brightness the status and motor LEDs were last sent with (0..255). */
unsigned board_bench_led_level(void);
/* One 50 ms tone (needs SW5 on). False while the previous tone still runs. */
bool board_bench_beep(void);
/* One tone of 1..650 ms (non-blocking: the board bench task starts it within
 * 5 ms). False while the previous tone still runs. */
bool board_bench_tone(uint16_t ms);
bool board_bench_take_power_sample(struct esc_power_sample *sample);

#endif
