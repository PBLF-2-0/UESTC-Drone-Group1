#include "status_ui.h"
#include "stage_control.h"
#include "stage_link.h"

/* The one colour table of the motor LEDs (docs: Include/status_ui.h). */
const struct ui_light_style ui_light_table[UI_LIGHT_COUNT] = {
    [UI_LIGHT_THROTTLE] = {0, 0, 0, 0, 0},
    [UI_LIGHT_IDLE]     = {40, 40, 40, 0, 0},       /* dim white */
    [UI_LIGHT_MANUAL]   = {255, 255, 255, 0, 0},    /* step 4 hop: white */
    [UI_LIGHT_HEIGHT]   = {0, 255, 0, 0, 0},        /* height hold: green */
    [UI_LIGHT_MOVE]     = {0, 200, 255, 0, 0},      /* move: cyan */
    [UI_LIGHT_BRAKE]    = {0, 200, 255, 0, 0},      /* brake: cyan (step 7 like move) */
    [UI_LIGHT_HOLD]     = {160, 0, 255, 0, 0},      /* position hold: violet */
    [UI_LIGHT_YAW]      = {160, 0, 255, 0, 0},      /* hold with yaw: violet (step 6) */
    [UI_LIGHT_STEPPED]  = {255, 120, 0, 250, 500},  /* amber, 2 Hz */
    [UI_LIGHT_RC_LOSS]  = {255, 0, 0, 200, 400},    /* red, 2.5 Hz */
    [UI_LIGHT_LANDING]  = {0, 0, 255, 1000, 2000},  /* blue, slow 0.5 Hz */
    [UI_LIGHT_CRASH]    = {255, 0, 0, 0, 0},        /* solid red */
    [UI_LIGHT_BATTERY]  = {255, 220, 0, 150, 1000}, /* low-battery warning: yellow, 150 ms flash at 1 Hz */
};

enum ui_light ui_light_select(const struct ui_light_input *in)
{
    if (in->crashed && !in->active) return UI_LIGHT_CRASH;
    if (!in->active) return in->motors ? UI_LIGHT_THROTTLE : UI_LIGHT_IDLE;
    if (in->rc_loss) return UI_LIGHT_RC_LOSS;
    if (in->stepped) return UI_LIGHT_STEPPED;
    if (in->landing || in->mode == STAGE_LAND) return UI_LIGHT_LANDING;
    if (in->battery_low) return UI_LIGHT_BATTERY;
    switch (in->mode) {
    case STAGE_MANUAL: return UI_LIGHT_MANUAL;
    case STAGE_HEIGHT: return UI_LIGHT_HEIGHT;
    case STAGE_MOVE: return UI_LIGHT_MOVE;
    case STAGE_BRAKE: return UI_LIGHT_BRAKE;
    case STAGE_HOLD: return UI_LIGHT_HOLD;
    case STAGE_YAW: return UI_LIGHT_YAW;
    default: return UI_LIGHT_IDLE;
    }
}

uint32_t ui_light_rgb(enum ui_light light, unsigned brightness, uint32_t now_ms)
{
    if ((unsigned)light >= UI_LIGHT_COUNT || brightness == 0u) return 0u;
    const struct ui_light_style *s = &ui_light_table[light];
    if (s->period_ms && now_ms % s->period_ms >= s->on_ms) return 0u;
    if (brightness > 255u) brightness = 255u;
    const uint8_t c[3] = {s->r, s->g, s->b};
    uint32_t out = 0;
    for (unsigned i = 0; i < 3u; ++i) out = (out << 8) | ((c[i] * brightness + 254u) / 255u);
    return out;
}

const struct ui_light_style ui_lamp_table[UI_LAMP_COUNT] = {
    [UI_LAMP_OFF]       = {0, 0, 0, 0, 0},
    [UI_LAMP_OK]        = {0, 255, 40, 0, 0},       /* solid bright green: ready / SBUS ok */
    [UI_LAMP_SAFE]      = {0, 90, 255, 0, 0},       /* solid calm blue: SWD low / BT 115200 */
    [UI_LAMP_WAIT]      = {255, 140, 0, 450, 1000}, /* amber slow blink 1 Hz */
    [UI_LAMP_LOW_BAT]   = {255, 220, 0, 180, 1000}, /* yellow short flash 1 Hz */
    [UI_LAMP_ARMING]    = {0, 230, 255, 125, 250},  /* cyan fast blink 4 Hz */
    [UI_LAMP_STICK]     = {255, 130, 0, 250, 500},  /* amber 2 Hz: center stick / RX held */
    [UI_LAMP_FAULT]     = {255, 0, 0, 200, 400},    /* red 2.5 Hz: fault / SWD-down / RX lost */
    [UI_LAMP_SOLID_RED] = {255, 0, 0, 0, 0},        /* solid red: latched crash */
    [UI_LAMP_BT_SLOW]   = {160, 60, 255, 450, 1000},/* purple slow blink 1 Hz: BT 9600 */
    [UI_LAMP_BT_IDLE]   = {0, 80, 220, 120, 2000},  /* soft blue heartbeat: BT standby */
};

enum ui_lamp ui_liftoff_craft_lamp(bool enabled, uint8_t state, uint8_t craft_block, bool battery_low, uint8_t degrade)
{
    if (!enabled || state == STAGE_LO_OFF) return UI_LAMP_OFF;
    if (craft_block == STAGE_LO_BLK_NONE) {
        const bool active = state == STAGE_LO_READY_GROUND || state == STAGE_LO_FLYING || state == STAGE_LO_LANDING;
        if (active && battery_low) return UI_LAMP_LOW_BAT;
        if (active && degrade != 0u) return UI_LAMP_WAIT;
        return UI_LAMP_OK;
    }
    if (craft_block == STAGE_LO_BLK_BATTERY) return UI_LAMP_LOW_BAT;
    if (craft_block == STAGE_LO_BLK_IMU || craft_block == STAGE_LO_BLK_RANGE) return UI_LAMP_WAIT;
    if (craft_block == STAGE_LO_BLK_CRASH) return UI_LAMP_SOLID_RED;
    return UI_LAMP_FAULT;
}

enum ui_lamp ui_liftoff_swd_lamp(bool enabled, uint8_t state, uint8_t swd_block)
{
    if (!enabled || state == STAGE_LO_OFF) return UI_LAMP_OFF;
    if (state == STAGE_LO_READY_GROUND || state == STAGE_LO_FLYING || state == STAGE_LO_LANDING) return UI_LAMP_OK;
    if (state == STAGE_LO_ARMING) return UI_LAMP_ARMING;
    if (state == STAGE_LO_WAIT_SWD_LOW || swd_block == STAGE_LO_BLK_SWD_HIGH) return UI_LAMP_FAULT;
    if (state == STAGE_LO_WAIT_NEUTRAL || swd_block == STAGE_LO_BLK_STICK || swd_block == STAGE_LO_BLK_SWA_LAND)
        return UI_LAMP_STICK;
    return UI_LAMP_SAFE;
}

enum ui_lamp ui_link_rx_lamp(bool rc_ok, bool radio_held, bool rc_loss)
{
    if (rc_loss || !rc_ok) return UI_LAMP_FAULT;
    if (radio_held) return UI_LAMP_STICK;
    return UI_LAMP_OK;
}

enum ui_lamp ui_link_bt_lamp(bool connected, uint32_t baud)
{
    if (!connected) return UI_LAMP_BT_IDLE;
    return baud < 38400u ? UI_LAMP_BT_SLOW : UI_LAMP_SAFE;
}

uint32_t ui_lamp_rgb(enum ui_lamp lamp, unsigned brightness, uint32_t now_ms)
{
    if ((unsigned)lamp >= UI_LAMP_COUNT || lamp == UI_LAMP_OFF || brightness == 0u) return 0u;
    const struct ui_light_style *s = &ui_lamp_table[lamp];
    if (s->period_ms && now_ms % s->period_ms >= s->on_ms) return 0u;
    if (brightness > 255u) brightness = 255u;
    const uint8_t c[3] = {s->r, s->g, s->b};
    uint32_t out = 0;
    for (unsigned i = 0; i < 3u; ++i) out = (out << 8) | ((c[i] * brightness + 254u) / 255u);
    return out;
}

static unsigned prompt_key_service(struct ui_keys *k, uint8_t stable, uint8_t pressed,
                                   uint8_t key, uint8_t mode, unsigned confirm_act,
                                   uint32_t now_ms, bool idle)
{
    unsigned act = 0u;
    if (pressed & key) {
        act |= UI_ACT_WAKE;
        if (k->prompt == UI_PROMPT_RESULT && k->result == UI_RES_REBOOTING) return act;
        if (!idle) {
            k->prompt = UI_PROMPT_RESULT;
            k->result = UI_RES_BUSY;
            k->holding = false;
            k->await_release = true;
            k->prompt_since = now_ms;
            return act;
        }
        if (k->prompt == mode && !k->await_release) {
            k->holding = true;
            k->hold_since = now_ms;
            k->prompt_since = now_ms;
            return act;
        }
        k->prompt = mode;
        k->result = UI_RES_NONE;
        k->await_release = true;
        k->holding = false;
        k->prompt_since = now_ms;
        return act;
    }
    if (k->prompt != mode) return 0u;
    if (!(stable & key)) {
        if (k->await_release || k->holding) {
            k->await_release = false;
            k->holding = false;
            k->prompt_since = now_ms;
        }
        return 0u;
    }
    if (k->holding) {
        k->prompt_since = now_ms;
        act |= UI_ACT_WAKE;
        if (!idle) {
            k->prompt = UI_PROMPT_RESULT;
            k->result = UI_RES_BUSY;
            k->holding = false;
            k->await_release = true;
            return act;
        }
        if ((uint32_t)(now_ms - k->hold_since) >= UI_PROMPT_HOLD_MS) {
            k->holding = false;
            k->await_release = true;
            k->prompt = UI_PROMPT_RESULT;
            k->result = (mode == UI_PROMPT_REBOOT) ? UI_RES_REBOOTING : UI_RES_NONE;
            k->prompt_since = now_ms;
            act |= confirm_act;
        }
    }
    return act;
}

unsigned ui_keys_step(struct ui_keys *k, uint8_t stable, uint32_t now_ms, bool sleeping, bool idle)
{
    const uint8_t pressed = (uint8_t)(stable & ~k->last);
    unsigned act = 0u;
    if (pressed) act |= UI_ACT_WAKE;

    /* USER (B1): short press wakes; held 2 s clears latched warnings once. */
    if (stable & UI_KEY_USER) {
        if (!k->user_held) { k->user_held = true; k->user_done = false; k->user_since = now_ms; }
        else if (!k->user_done && (uint32_t)(now_ms - k->user_since) >= UI_CLEAR_HOLD_MS) {
            k->user_done = true; act |= UI_ACT_CLEAR;
        }
    } else k->user_held = false;

    /* K3 (SW8): wake -> home (Page 0); awake in prompt -> exit to Page 0; awake -> next page. */
    if (pressed & UI_KEY_SW8) {
        if (k->prompt == UI_PROMPT_RESULT && k->result == UI_RES_REBOOTING) {
            /* Reboot already confirmed and executing. */
        } else if (sleeping || k->prompt != UI_PROMPT_NONE) {
            k->prompt = UI_PROMPT_NONE;
            k->result = UI_RES_NONE;
            k->holding = false;
            k->await_release = false;
            act |= UI_ACT_HOME;
        } else {
            act |= UI_ACT_NEXT;
        }
    }

    /* K2 (SW7): two-stage quick level trim; K1 (SW6): two-stage soft MCU reboot. */
    act |= prompt_key_service(k, stable, pressed, UI_KEY_SW7, UI_PROMPT_TRIM, UI_ACT_TRIM, now_ms, idle);
    act |= prompt_key_service(k, stable, pressed, UI_KEY_SW6, UI_PROMPT_REBOOT, UI_ACT_REBOOT, now_ms, idle);

    /* Auto-exit prompt on idle loss or 5 s inactivity; auto-exit result banner after 2.5 s. */
    if (k->prompt == UI_PROMPT_TRIM || k->prompt == UI_PROMPT_REBOOT) {
        if (!idle || (!k->holding && (uint32_t)(now_ms - k->prompt_since) >= UI_PROMPT_TIMEOUT_MS)) {
            k->prompt = UI_PROMPT_NONE;
            k->result = UI_RES_NONE;
            k->holding = false;
            k->await_release = false;
            act |= UI_ACT_HOME;
        }
    } else if (k->prompt == UI_PROMPT_RESULT && k->result != UI_RES_REBOOTING) {
        if ((uint32_t)(now_ms - k->prompt_since) >= UI_RESULT_HOLD_MS) {
            k->prompt = UI_PROMPT_NONE;
            k->result = UI_RES_NONE;
            k->holding = false;
            k->await_release = false;
            act |= UI_ACT_HOME;
        }
    }

    k->last = stable;
    return act;
}

unsigned ui_keys_update(struct ui_keys *k, uint8_t stable, uint32_t now_ms)
{
    return ui_keys_step(k, stable, now_ms, false, true);
}

void ui_keys_set_result(struct ui_keys *k, uint8_t result, uint32_t now_ms)
{
    k->prompt = UI_PROMPT_RESULT;
    k->result = result;
    k->holding = false;
    k->await_release = false;
    k->prompt_since = now_ms;
}

uint8_t ui_keys_countdown_s(const struct ui_keys *k, uint32_t now_ms)
{
    if (k->prompt != UI_PROMPT_TRIM && k->prompt != UI_PROMPT_REBOOT) return 0u;
    const uint32_t limit = k->holding ? UI_PROMPT_HOLD_MS : UI_PROMPT_TIMEOUT_MS;
    const uint32_t since = k->holding ? k->hold_since : k->prompt_since;
    const uint32_t elapsed = (uint32_t)(now_ms - since);
    if (elapsed >= limit) return 0u;
    return (uint8_t)((limit - elapsed + 999u) / 1000u);
}

unsigned ui_page_after(unsigned page, unsigned actions)
{
    if (actions & UI_ACT_HOME) return 0u;
    page %= UI_PAGES;
    if (actions & UI_ACT_NEXT) page = (page + 1u) % UI_PAGES;
    if (actions & UI_ACT_PREV) page = (page + UI_PAGES - 1u) % UI_PAGES;
    return page;
}

uint8_t ui_warning_latch(uint8_t latched, uint16_t events)
{
    uint8_t w = UI_WARN_NONE;
    if (events & STAGE_EV_CRASH) w = UI_WARN_CRASH;
    else if (events & STAGE_EV_RC_LOSS) w = UI_WARN_RC_LOSS;
    else if (events & (STAGE_EV_BATTERY_LAND | STAGE_EV_BATTERY_WARN)) w = UI_WARN_BATTERY;
    else if (events & STAGE_EV_STEPPED) w = UI_WARN_STEPPED;
    else if (events & STAGE_EV_DEGRADE) w = UI_WARN_DEGRADE;
    return w > latched ? w : latched;
}

const char *ui_warning_text(uint8_t warning)
{
    static const char *const text[] = {"", "DEGRADED", "STEPPED THRUST", "LOW BATTERY", "RX LOST", "CRASH"};
    return warning < sizeof text / sizeof text[0] ? text[warning] : "";
}

uint16_t ui_finder_update(struct ui_finder *f, const struct ui_finder_input *in, uint32_t now_ms)
{
    const bool rc_recovered = !f->prev_rc_ok && in->rc_ok;
    const bool swd_changed = in->rc_ok && f->have_swd && (in->swd_high != f->prev_swd_high);
    f->prev_rc_ok = in->rc_ok;
    if (in->rc_ok) { f->prev_swd_high = in->swd_high; f->have_swd = true; }

    if (!in->enabled) {
        f->was_active = in->active;
        f->run_rc_loss = false;
        f->crash_armed = false;
        f->loss_armed = false;
        f->beeping = false;
        return 0u;
    }
    if (in->active) {
        if (!f->was_active) {
            f->run_rc_loss = false;
            f->crash_armed = false;
            f->loss_armed = false;
            f->beeping = false;
        }
        if (in->rc_loss) f->run_rc_loss = true;
        f->was_active = true;
        return 0u;
    }
    if (f->was_active) {
        f->was_active = false;
        if (in->crashed) {
            f->crash_armed = true;
            f->beeping = false;
        } else if (f->run_rc_loss && !in->rc_ok) {
            f->loss_armed = true;
            f->loss_since_ms = now_ms;
            f->beeping = false;
        }
        f->run_rc_loss = false;
    }
    if (in->user_pressed || rc_recovered || swd_changed) {
        f->crash_armed = false;
        f->loss_armed = false;
        f->beeping = false;
        return 0u;
    }
    if (in->rc_ok) f->loss_armed = false;
    if (!in->idle) return 0u;

    const bool due = f->crash_armed ||
        (f->loss_armed && (uint32_t)(now_ms - f->loss_since_ms) >= UI_FINDER_DELAY_MS);
    if (!due) { f->beeping = false; return 0u; }
    if (!f->beeping || (uint32_t)(now_ms - f->last_beep_ms) >= UI_FINDER_PERIOD_MS) {
        f->beeping = true;
        f->last_beep_ms = now_ms;
        return UI_FINDER_TONE_MS;
    }
    return 0u;
}
