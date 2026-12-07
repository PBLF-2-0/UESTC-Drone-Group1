#ifndef STATUS_UI_H
#define STATUS_UI_H
/* Board status UI: motor LED colours by flight level, the three board keys
 * of the screen and the latched warning. Keys only page the screen and
 * acknowledge warnings without altering controller logic.
 *
 * Motor LEDs (RGB2..RGB5, all four the same), priority top down:
 *   crash (run ended tipped over)       solid red, until USER 2 s or the next run
 *   receiver lost (failsafe descent)    red, blinking 2.5 Hz
 *   stepped thrust (stage_control)      amber, blinking 2 Hz
 *   landing (station STOP, low battery,
 *     SWA middle descend, mode LAND)     blue, slow blink 0.5 Hz
 *   low-battery warning (parameter 41)  yellow, a short flash every second
 *                                       (the rest of the run, unless above)
 *   level flown                         one steady colour per level (table)
 *   no run, motors still                dim white
 *   no run, a bench motor spinning      the old throttle colour (board_bench)
 * Brightness: the board's level (fixed 1..3 or automatic from the light
 * sensor) scales every colour; indicator bit 1 off keeps them dark. */
#include <stdbool.h>
#include <stdint.h>

enum ui_light {
    UI_LIGHT_THROTTLE, /* legacy: output throttle colour while a bench motor spins */
    UI_LIGHT_IDLE,
    UI_LIGHT_MANUAL, UI_LIGHT_HEIGHT, UI_LIGHT_MOVE, UI_LIGHT_BRAKE, UI_LIGHT_HOLD, UI_LIGHT_YAW,
    UI_LIGHT_STEPPED, UI_LIGHT_RC_LOSS, UI_LIGHT_LANDING, UI_LIGHT_CRASH,
    UI_LIGHT_BATTERY, /* low-battery warning (stage_battery_check) */
    UI_LIGHT_COUNT
};
/* period_ms 0: steady; else lit for on_ms of every period_ms. */
struct ui_light_style { uint8_t r, g, b; uint16_t on_ms, period_ms; };
extern const struct ui_light_style ui_light_table[UI_LIGHT_COUNT];

struct ui_light_input {
    bool active;      /* a stage run (live or preview) */
    bool motors;      /* a bench or check motor is spinning (no run) */
    bool rc_loss, stepped, landing, crashed;
    bool battery_low; /* the low-battery warning of this run (parameter 41) */
    uint8_t mode;     /* enum stage_mode flown */
};
enum ui_light ui_light_select(const struct ui_light_input *in);
/* 0xRRGGBB of the light at brightness 0..255 (the RGB level), rounded up so
 * a lit channel never vanishes at the lowest level; 0 in the dark part of a
 * blink. UI_LIGHT_THROTTLE returns 0 (the caller keeps the throttle colour). */
uint32_t ui_light_rgb(enum ui_light light, unsigned brightness, uint32_t now_ms);

/* v3.5 board status LEDs:
 * - RGB1 (led 0): SBUS receiver link (all modes)
 * - RGB2..RGB5 (led 1..4): 4 motor LEDs (flight level / bench throttle)
 * - RGB6 (led 5): HC-05 Bluetooth link (all modes)
 * - RGB7 (led 6): Lift off craft self-check; RGB8 (led 7): SWD switch (both green to fly). */
enum ui_lamp {
    UI_LAMP_OFF = 0,
    UI_LAMP_OK,        /* solid green: craft ready / SWD armed / SBUS valid */
    UI_LAMP_SAFE,      /* solid calm blue: SWD safely low / BT 115200 connected */
    UI_LAMP_WAIT,      /* amber slow blink 1 Hz: warming up / degrade notice */
    UI_LAMP_LOW_BAT,   /* yellow short flash 1 Hz: low battery */
    UI_LAMP_ARMING,    /* cyan fast blink 4 Hz: holding SWD 0.5 s arm confirm */
    UI_LAMP_STICK,     /* amber blink 2 Hz: stick / SWA / SBUS frame held */
    UI_LAMP_FAULT,     /* red fast blink 2.5 Hz: fault / SWD-down lock / RX lost */
    UI_LAMP_SOLID_RED, /* solid red: latched crash */
    UI_LAMP_BT_SLOW,   /* purple slow blink 1 Hz: BT connected at 9600 baud */
    UI_LAMP_BT_IDLE,   /* soft blue heartbeat 0.5 Hz: BT standby / disconnected */
    UI_LAMP_COUNT
};
extern const struct ui_light_style ui_lamp_table[UI_LAMP_COUNT];
enum ui_lamp ui_liftoff_craft_lamp(bool enabled, uint8_t state, uint8_t craft_block, bool battery_low, uint8_t degrade);
enum ui_lamp ui_liftoff_swd_lamp(bool enabled, uint8_t state, uint8_t swd_block);
enum ui_lamp ui_link_rx_lamp(bool rc_ok, bool radio_held, bool rc_loss);
enum ui_lamp ui_link_bt_lamp(bool connected, uint32_t baud);
uint32_t ui_lamp_rgb(enum ui_lamp lamp, unsigned brightness, uint32_t now_ms);

/* Keys: bit values of the debounced key byte (PERI value 0).
 * Silkscreen labels on the top-left 3 custom keys: K1 = SW6 (PC0, reboot),
 * K2 = SW7 (PC3, level trim), K3 = SW8 (PA15, wake-to-home / cycle 5 pages).
 * USER (B1) held 2 s clears latched warnings; any key wakes the screen. */
enum { UI_KEY_USER = 1, UI_KEY_SW6 = 2, UI_KEY_SW7 = 4, UI_KEY_SW8 = 8 };
enum {
    UI_PAGES = 5,
    UI_CLEAR_HOLD_MS = 2000,
    UI_PROMPT_HOLD_MS = 3000,
    UI_PROMPT_TIMEOUT_MS = 5000,
    UI_RESULT_HOLD_MS = 2500
};
enum ui_action {
    UI_ACT_NEXT = 1,
    UI_ACT_PREV = 2,
    UI_ACT_CLEAR = 4,
    UI_ACT_WAKE = 8,
    UI_ACT_HOME = 16,
    UI_ACT_TRIM = 32,
    UI_ACT_REBOOT = 64
};
enum ui_prompt {
    UI_PROMPT_NONE = 0,
    UI_PROMPT_TRIM,      /* K2 short press -> awaiting release + 3 s hold */
    UI_PROMPT_REBOOT,    /* K1 short press -> awaiting release + 3 s hold */
    UI_PROMPT_RESULT     /* outcome banner (2.5 s) or rebooting */
};
enum ui_prompt_result {
    UI_RES_NONE = 0,
    UI_RES_BUSY,         /* K1/K2 refused while flight/motors/bench active */
    UI_RES_TRIM_OK,      /* level trim captured */
    UI_RES_TRIM_IMU,     /* IMU not valid / bias not ready */
    UI_RES_TRIM_MOVE,    /* craft moving (>= 3 deg/s) */
    UI_RES_TRIM_TILT,    /* attitude offset > 10 deg */
    UI_RES_REBOOTING     /* confirmed soft MCU reboot */
};
struct ui_keys {
    uint8_t last;
    bool user_held, user_done;
    uint32_t user_since;
    uint8_t prompt, result;
    bool await_release, holding;
    uint32_t prompt_since, hold_since;
};
/* Key + two-stage prompt state machine.
 * sleeping: OLED currently asleep (K3 wakes to Page 0 without advancing).
 * idle: no flight, no spinning motors, no PID bench/trial active (gates K1/K2). */
unsigned ui_keys_step(struct ui_keys *k, uint8_t stable, uint32_t now_ms, bool sleeping, bool idle);
/* Convenience wrapper assuming awake & idle. */
unsigned ui_keys_update(struct ui_keys *k, uint8_t stable, uint32_t now_ms);
/* Shows a result banner (e.g. TRIM OK / ERR / BUSY) for UI_RESULT_HOLD_MS. */
void ui_keys_set_result(struct ui_keys *k, uint8_t result, uint32_t now_ms);
/* Remaining whole seconds (rounded up) for the active hold (3..1) or auto-exit (5..1). */
uint8_t ui_keys_countdown_s(const struct ui_keys *k, uint32_t now_ms);
unsigned ui_page_after(unsigned page, unsigned actions);

/* Latched warning, most severe kept until cleared (USER 2 s). */
enum ui_warning { UI_WARN_NONE, UI_WARN_DEGRADE, UI_WARN_STEPPED, UI_WARN_BATTERY, UI_WARN_RC_LOSS, UI_WARN_CRASH };
/* events: STAGE_EV_* bits taken this loop. */
uint8_t ui_warning_latch(uint8_t latched, uint16_t events);
const char *ui_warning_text(uint8_t warning);

/* Standalone lost-craft finder beacon state machine.
 * Active only when enabled (LIFTOFF_MODE && LIFTOFF_BEEP) and idle after a
 * standalone crash (immediate) or an airborne RC-loss landing (after 15 s of
 * continued RC loss). Emits a 120 ms tone every 3 s (hardware-gated by SW5);
 * silenced immediately on USER press, RC recovery, SWD toggle or a new run.
 * Never beeps on an unflown craft sitting on the bench. */
enum {
    UI_FINDER_DELAY_MS = 15000u,
    UI_FINDER_PERIOD_MS = 3000u,
    UI_FINDER_TONE_MS = 120u
};
struct ui_finder {
    bool was_active, run_rc_loss, prev_rc_ok, prev_swd_high, have_swd;
    bool crash_armed, loss_armed, beeping;
    uint32_t loss_since_ms, last_beep_ms;
};
struct ui_finder_input {
    bool enabled;       /* PARAM_LIFTOFF_MODE != 0 && PARAM_LIFTOFF_BEEP != 0 */
    bool active;        /* flight controller currently active */
    bool idle;          /* no flight, no spinning motors, no bench/PID trial */
    bool crashed;       /* crash event or latched Lift off crash */
    bool rc_loss;       /* airborne RC-loss failsafe during the run */
    bool rc_ok;         /* receiver currently valid */
    bool swd_high;      /* current SWD switch state (meaningful when rc_ok) */
    bool user_pressed;  /* USER key pressed/held (silences immediately) */
};
/* Returns UI_FINDER_TONE_MS (120) when a finder beep is due, else 0. */
uint16_t ui_finder_update(struct ui_finder *f, const struct ui_finder_input *in, uint32_t now_ms);

#endif
