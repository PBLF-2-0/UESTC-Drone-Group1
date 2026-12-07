#include "oled_status.h"
#include "telemetry.h"
#include "motor_dshot.h"
#include "rc_input.h"
#include "stage_link.h"
#include "status_ui.h"

static void draw_measurement(struct oled_frame *frame, unsigned page, const char *label,
                             uint32_t milli, bool valid, bool precise, const char *unit)
{
    char line[21] = {0};
    struct text_buffer text = {line, sizeof line, 0};
    text_append(&text, label);
    if (valid) {
        const uint32_t fraction = milli % 1000u;
        text_u32(&text, milli / 1000u);
        text_append(&text, ".");
        text_u32(&text, fraction / 100u);
        text_u32(&text, fraction / 10u % 10u);
        if (precise) text_u32(&text, fraction % 10u);
    } else {
        text_append(&text, precise ? "--.---" : "--.--");
    }
    text_append(&text, unit);
    oled_draw_text(frame, 2u, page, 1u, line);
}

void oled_render_status(struct oled_frame *frame, const struct motor_bench *motor,
                        const struct esc_power_sample *power, uint8_t active_motors,
                        bool motor_fault, bool imu_valid, bool receiver_valid, uint8_t cells)
{
    static const char *const phase_label[] = {
        [BENCH_ARMING] = " ARMING",
        [BENCH_WAIT_RELEASE] = " RELEASE B1",
        [BENCH_READY] = " READY",
        [BENCH_HOLDING] = " HOLD B1",
        [BENCH_RUNNING] = " RUNNING",
        [BENCH_REMOTE_SAFE] = "BT SAFE",
        [BENCH_REMOTE_ARMED] = "BT ARMED",
        [BENCH_REMOTE_LOST] = "BT LOST"
    };
    const unsigned phase = (unsigned)motor->phase;
    char title[16] = {0};
    struct text_buffer status = {title, sizeof title, 0};
    if (phase >= BENCH_REMOTE_SAFE && phase <= BENCH_REMOTE_LOST) {
        text_append(&status, phase_label[phase]);
    } else if (active_motors & (active_motors - 1u)) {
        text_append(&status, "M");
        for (unsigned i = 0; i < MOTOR_BENCH_CHANNELS; ++i)
            if (active_motors & (1u << i)) text_u32(&status, i + 1u);
        text_append(&status, " RUN");
    } else {
        text_append(&status, "M");
        if (motor->selected < MOTOR_BENCH_CHANNELS)
            text_u32(&status, (uint32_t)motor->selected + 1u);
        else
            text_append(&status, "-");
        text_append(&status, phase < sizeof phase_label / sizeof phase_label[0]
                             ? phase_label[phase] : " --");
    }
    char command[7] = {0};
    struct text_buffer text = {command, sizeof command, 0};

    *frame = (struct oled_frame){0};
    oled_draw_text(frame, 2, 0, 1, title);
#if defined(ENABLE_DSHOT) && ENABLE_DSHOT
    const uint32_t value = motor->pulse_us == MOTOR_TEST_US ? DSHOT_BENCH_THROTTLE : 0u;
    text_append(&text, "DS");
    if (value < 1000u) text_append(&text, "0");
    if (value < 100u) text_append(&text, "0");
    if (value < 10u) text_append(&text, "0");
    text_u32(&text, value);
    oled_draw_text(frame, 89u, 0u, 1u, motor_fault ? "DS ERR" : command);
#else
    const uint32_t value = motor->pulse_us;
    text_append(&text, "PW");
    if (value < 1000u) text_append(&text, "0");
    if (value < 100u) text_append(&text, "0");
    if (value < 10u) text_append(&text, "0");
    text_u32(&text, value);
    oled_draw_text(frame, 89u, 0u, 1u, motor_fault ? "PW ERR" : command);
#endif
    draw_measurement(frame, 1u, "VIN ", power->vin_prot_mv, (power->flags & ESC_VIN_VALID) != 0u,
                     false, "V");
    draw_measurement(frame, 2u, "CUR ", power->current_ma, (power->flags & ESC_CURRENT_CALIBRATED) != 0u,
                     false, "A");
    draw_measurement(frame, 3u, "CUR PIN ", power->cur_pin_mv, (power->flags & ESC_CUR_VOLTAGE_VALID) != 0u,
                     true, "V");
    char battery[7] = {0};
    struct text_buffer battery_text = {battery, sizeof battery, 0};
    uint8_t percent;
    text_append(&battery_text, "B~");
    if (cells == 3u && esc_battery_3s_percent(power, &percent)) text_u32(&battery_text, percent);
    else text_append(&battery_text, "--");
    text_append(&battery_text, "%");
    oled_draw_text(frame, 91, 1, 1, cells == 4u ? "4S --" : battery);
#if RC_MODE_PPM
    const char *rx = receiver_valid ? "PPM+ " : "PPM- ";
#else
    const char *rx = receiver_valid ? "SBUS+" : "SBUS-";
#endif
    oled_draw_text(frame, 77, 2, 1, imu_valid ? "I+" : "I-");
    oled_draw_text(frame, 95, 2, 1, rx);
    oled_draw_text(frame, 91, 3, 1, "RPM --");
}

/* ---- v3.1 flight screen (Include/oled_status.h) ---- */
static void fixed(struct text_buffer *t, int32_t value, unsigned decimals)
{
    /* value in units of 10^-decimals, printed with a sign only when negative */
    static const uint32_t scale[4] = {1u, 10u, 100u, 1000u};
    if (decimals > 3u) decimals = 3u;
    uint32_t magnitude = value < 0 ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
    if (value < 0) text_append(t, "-");
    text_u32(t, magnitude / scale[decimals]);
    if (!decimals) return;
    text_append(t, ".");
    uint32_t fraction = magnitude % scale[decimals];
    for (uint32_t digit = scale[decimals] / 10u; digit; digit /= 10u) {
        text_u32(t, fraction / digit);
        fraction %= digit;
    }
}

static const char *level_name(uint8_t mode)
{
    static const char *const names[] = {"MAN", "ALT", "MOVE", "BRK", "HOLD", "YAW", "LAND"};
    return mode >= 3u && mode <= 9u ? names[mode - 3u] : "---";
}

static void flight_line(const struct oled_view *v, unsigned line, struct text_buffer *t)
{
    static const char *const swa[] = {"DN", "MID", "UP", "--"};
    static const char *const degrade[] = {"", "DEG: FLOW LOST", "DEG: RANGE BAD", "DEG: BARO BAD", "STEPPED THRUST"};
    static const char *const run[] = {"NORMAL", "ON GROUND", "TAKEOFF", "LANDING", "LOW BAT LANDING",
                                      "RX LOST DESCEND", "RUN ENDED"};
    static const char *const warn[] = {"", "DEGRADED", "STEPPED THRUST", "LOW BATTERY", "RX LOST", "CRASH"};
    switch (line) {
    case 0:
        text_append(t, "S");
        if (v->step) text_u32(t, v->step); else text_append(t, "-");
        text_append(t, " ");
        text_append(t, v->live ? level_name(v->mode) : "END");
        text_append(t, " SWA:");
        text_append(t, swa[v->swa < 4u ? v->swa : 3u]);
        if (v->preview) text_append(t, " PRV");
        break;
    case 1:
        /* Receiver loss and landings first, then a degrade, then the
         * latched warning; the state otherwise. */
        if (v->run == OLED_RUN_RC_LOSS || v->run == OLED_RUN_BATTERY || v->run == OLED_RUN_LANDING)
            text_append(t, run[v->run]);
        else if (v->degrade >= 1u && v->degrade <= 4u) text_append(t, degrade[v->degrade]);
        else if (v->warning && v->warning < 6u) { text_append(t, "!"); text_append(t, warn[v->warning]); }
        else text_append(t, run[v->run <= OLED_RUN_ENDED ? v->run : 0u]);
        break;
    case 2:
        text_append(t, "H ");
        if (v->height_ok) { fixed(t, v->height_cm, 2u); text_append(t, "M"); } else text_append(t, "--");
        text_append(t, " ");
        if (v->pack_ok) { fixed(t, (v->pack_mv + 50u) / 100u, 1u); text_append(t, "V"); } else text_append(t, "--V");
        text_append(t, " ");
        if (v->percent_ok) text_u32(t, v->percent); else text_append(t, "--");
        text_append(t, "%");
        break;
    default:
        if (v->rec == OLED_REC_ON) { text_append(t, "REC "); text_u32(t, v->rec_minutes); text_append(t, " MIN LEFT"); }
        else if (v->rec == OLED_REC_EXPORT) text_append(t, "EXPORT!");
        else if (v->rec == OLED_REC_READY) text_append(t, "REC READY");
        else text_append(t, "REC --");
        break;
    }
}

static void help_line(unsigned line, struct text_buffer *t)
{
    static const char *const rows[4] = {
        "L:RX/BT R:CHK/SWD",
        "K3:WAKE/PAGE K2:TRIM",
        "K1:REBOOT HOLD 3S",
        "USER:2S CLR M2-5:MOD"
    };
    if (line < 4u) text_append(t, rows[line]);
}

/* ---- v3.5 3-row hero screens (Lift off home, PWR, SENS, LINK, prompts) ---- */
static const char *liftoff_mode_name(uint8_t mode)
{
    switch (mode) {
    case STAGE_MANUAL: return "STEP";
    case STAGE_HEIGHT: return "ALT";
    case STAGE_MOVE: case STAGE_BRAKE: return "MOVE";
    case STAGE_HOLD: return "HOLD";
    case STAGE_YAW: return "YAW";
    case STAGE_LAND: return "LAND";
    default: return "---";
    }
}

static bool liftoff_block_is_error(uint8_t block)
{
    return block == STAGE_LO_BLK_CRASH || block == STAGE_LO_BLK_RESET ||
           block == STAGE_LO_BLK_POWER || block == STAGE_LO_BLK_BATTERY ||
           block == STAGE_LO_BLK_CONFIG || block == STAGE_LO_BLK_FLOW_CAL ||
           block == STAGE_LO_BLK_ACCEL_CAL || block == STAGE_LO_BLK_RECORD;
}

static const char *liftoff_block_text(uint8_t block)
{
    switch (block) {
    case STAGE_LO_BLK_CRASH:     return "CRASH!";
    case STAGE_LO_BLK_RESET:     return "RESET!";
    case STAGE_LO_BLK_POWER:     return "PWR ERR";
    case STAGE_LO_BLK_BATTERY:   return "LOW BAT";
    case STAGE_LO_BLK_RC:        return "NO RX";
    case STAGE_LO_BLK_IMU:       return "GYRO...";
    case STAGE_LO_BLK_RANGE:     return "NO RNG";
    case STAGE_LO_BLK_CONFIG:    return "NO CFG";
    case STAGE_LO_BLK_FLOW_CAL:  return "CAL FLOW";
    case STAGE_LO_BLK_RECORD:    return "REC FULL";
    case STAGE_LO_BLK_ACCEL_CAL: return "ACC CAL";
    case STAGE_LO_BLK_BUSY:      return "BUSY";
    case STAGE_LO_BLK_SWD_HIGH:  return "SWD DOWN";
    case STAGE_LO_BLK_SWA_LAND:  return "SWA LAND";
    case STAGE_LO_BLK_STICK:     return "STK HIGH";
    default:                     return "CHECK...";
    }
}

static void append_percent(struct text_buffer *t, const struct oled_view *v)
{
    if (v->percent_ok) text_u32(t, v->percent > 100u ? 100u : v->percent);
    else text_append(t, "--");
    text_append(t, "%");
}

static void append_pack_v(struct text_buffer *t, const struct oled_view *v)
{
    if (v->pack_ok) { fixed(t, (v->pack_mv + 50u) / 100u, 1u); text_append(t, "V"); }
    else text_append(t, "--V");
}

static void append_swa_mode(struct text_buffer *t, const struct oled_view *v)
{
    static const char *const swa[] = {"DN:", "MID:", "UP:", "--:"};
    text_append(t, swa[v->swa < 4u ? v->swa : 3u]);
    text_append(t, v->lo_swa_mode ? liftoff_mode_name(v->lo_swa_mode) : level_name(v->mode));
}

static void liftoff_parts(const struct oled_view *v, unsigned row, struct text_buffer *l, struct text_buffer *r)
{
    if (row == 0u) {
        const char *hero = "WAIT";
        switch (v->lo_state) {
        case STAGE_LO_FLYING: hero = "FLY"; break;
        case STAGE_LO_LANDING: hero = "LAND"; break;
        case STAGE_LO_READY_GROUND: case STAGE_LO_STANDBY: hero = "READY"; break;
        case STAGE_LO_ARMING: hero = "ARM.."; break;
        case STAGE_LO_WAIT_SWD_LOW:
            hero = v->lo_craft_block == STAGE_LO_BLK_CRASH ? "ERR" : "WAIT";
            break;
        case STAGE_LO_WAIT_PREARM:
            hero = liftoff_block_is_error(v->lo_craft_block) ? "ERR" : "WAIT";
            break;
        default: hero = "WAIT"; break;
        }
        text_append(l, hero);
        append_percent(r, v);
    } else if (row == 1u) {
        if (v->lo_state == STAGE_LO_FLYING) {
            if (v->run == OLED_RUN_RC_LOSS) text_append(l, "RX LOST");
            else if (v->degrade == STAGE_DEG_FLOW) text_append(l, "DEG:FLOW");
            else if (v->degrade == STAGE_DEG_RANGE) text_append(l, "DEG:RNG");
            else if (v->degrade == STAGE_DEG_BARO) text_append(l, "DEG:BARO");
            else if (v->degrade == STAGE_DEG_STEPPED) text_append(l, "STEPPED");
            else if (v->degrade == STAGE_DEG_DIVERGE) text_append(l, "DEG:DIV");
            else if (v->height_ok) { text_append(l, "H "); fixed(l, v->height_cm, 2u); text_append(l, "M"); }
            else text_append(l, "H --");
        } else if (v->lo_state == STAGE_LO_LANDING) {
            if (v->run == OLED_RUN_RC_LOSS) text_append(l, "RX LOST");
            else if (v->run == OLED_RUN_BATTERY) text_append(l, "LOW BAT");
            else if (v->height_ok) { text_append(l, "H "); fixed(l, v->height_cm, 2u); text_append(l, "M"); }
            else text_append(l, "DESCEND");
        } else if (v->lo_state == STAGE_LO_READY_GROUND) {
            text_append(l, "PUSH UP");
        } else if (v->lo_state == STAGE_LO_ARMING) {
            text_append(l, "HOLD...");
        } else if (v->lo_state == STAGE_LO_STANDBY) {
            text_append(l, "SWD UP");
        } else if (v->lo_state == STAGE_LO_WAIT_NEUTRAL) {
            text_append(l, v->lo_swd_block == STAGE_LO_BLK_SWA_LAND ? "SWA LAND" : "STK HIGH");
        } else if (v->lo_state == STAGE_LO_WAIT_SWD_LOW) {
            text_append(l, v->lo_craft_block == STAGE_LO_BLK_CRASH ? "CRASH!" : "SWD DOWN");
        } else if (v->lo_state == STAGE_LO_WAIT_PREARM) {
            text_append(l, liftoff_block_text(v->lo_craft_block));
        } else {
            text_append(l, "STANDBY");
        }
        append_pack_v(r, v);
    } else if (row == 2u) {
        append_swa_mode(l, v);
        if (v->rec == OLED_REC_ON) {
            text_append(r, "REC");
        } else if (v->saving) {
            text_append(r, "SAVE");
        } else if (v->lo_ceiling_dm > 0u) {
            text_append(r, "MAX");
            fixed(r, v->lo_ceiling_dm, 1u);
            text_append(r, "M");
        }
    }
}

static void power_parts(const struct oled_view *v, unsigned row, struct text_buffer *l, struct text_buffer *r)
{
    if (row == 0u) {
        append_percent(l, v);
        append_pack_v(r, v);
    } else if (row == 1u) {
        if (v->pack_ok && v->cells > 0u) {
            const uint32_t cell_mv = (v->pack_mv + v->cells / 2u) / v->cells;
            fixed(l, (int32_t)((cell_mv + 5u) / 10u), 2u);
            text_append(l, "V/S");
        } else {
            text_append(l, "-.--V/S");
        }
        if (v->current_ok) { fixed(r, (int32_t)((v->current_ma + 50u) / 100u), 1u); text_append(r, "A"); }
        else text_append(r, "--A");
    } else if (row == 2u) {
        if (v->cells > 0u) text_u32(l, v->cells); else text_append(l, "-");
        text_append(l, "S");
        text_append(r, "WARN");
        if (v->warn_cell_dv) fixed(r, v->warn_cell_dv, 1u); else text_append(r, "--");
        text_append(r, " LAND");
        if (v->land_cell_dv) fixed(r, v->land_cell_dv, 1u); else text_append(r, "--");
    }
}

static void sensor_parts(const struct oled_view *v, unsigned row, struct text_buffer *l, struct text_buffer *r)
{
    const uint8_t fault_mask = STAGE_FH_RANGE_BAD | STAGE_FH_BARO_BAD | STAGE_FH_FLOW_BAD |
                               STAGE_FH_VIBRATION | STAGE_FH_RANGE_STUCK | STAGE_FH_MAG_BAD;
    if (row == 0u) {
        const bool ok = v->imu_ok && v->range_ok && v->baro_ok && (v->health & fault_mask) == 0u;
        text_append(l, "SENS");
        text_append(r, ok ? "OK" : "ERR");
    } else if (row == 1u) {
        text_append(l, v->imu_ok ? "I+ R:" : "I- R:");
        if (v->health & (STAGE_FH_RANGE_BAD | STAGE_FH_RANGE_STUCK)) text_append(l, "BAD");
        else if (v->range_ok) { fixed(l, (int32_t)((v->range_mm + 5u) / 10u), 2u); text_append(l, "M"); }
        else text_append(l, "--");
        text_append(l, " ");
        text_append(l, (v->health & STAGE_FH_BARO_BAD) ? "B:BAD" : v->baro_ok ? "B+" : "B-");
    } else if (row == 2u) {
        text_append(l, "F:");
        if (v->health & STAGE_FH_FLOW_BAD) text_append(l, "BAD");
        else if (v->flow_ok) { text_append(l, "Q"); text_u32(l, v->flow_quality); }
        else text_append(l, "--");
        text_append(l, " ");
        text_append(l, (v->health & STAGE_FH_MAG_BAD) ? "M:BAD" : v->mag_ok ? "M+" : "M-");
        if (v->health & STAGE_FH_VIBRATION) text_append(r, "VIB!");
    }
}

static void link_parts(const struct oled_view *v, unsigned row, struct text_buffer *l, struct text_buffer *r)
{
    if (row == 0u) {
        text_append(l, !v->rx_ok ? "NO RX" : v->rx_held ? "RX..." : "RX OK");
        text_append(r, v->bt_ok ? "BT+" : "BT-");
    } else if (row == 1u) {
        append_swa_mode(l, v);
        text_append(r, !v->rx_ok ? "SWD:--" : v->swd_high ? "SWD:UP" : "SWD:DN");
    } else if (row == 2u) {
        if (v->baud >= 100000u) { text_u32(l, v->baud / 1000u); text_append(l, "K"); }
        else if (v->baud >= 1000u) { fixed(l, (int32_t)(v->baud / 100u), 1u); text_append(l, "K"); }
        else text_append(l, "--K");
        if (v->rec == OLED_REC_ON) { text_append(r, "REC:"); text_u32(r, v->rec_minutes); text_append(r, "M"); }
        else if (v->rec == OLED_REC_READY) text_append(r, "REC:READY");
        else if (v->rec == OLED_REC_EXPORT) text_append(r, "REC:EXP!");
        else text_append(r, "REC:--");
    }
}

static void append_trim_ddeg(struct text_buffer *t, int16_t cdeg)
{
    const int32_t ddeg = (cdeg >= 0 ? cdeg + 5 : cdeg - 5) / 10;
    if (ddeg >= 0) text_append(t, "+");
    fixed(t, ddeg, 1u);
}

static void prompt_parts(const struct oled_view *v, unsigned row, struct text_buffer *l, struct text_buffer *r)
{
    if (v->prompt == UI_PROMPT_TRIM || v->prompt == UI_PROMPT_REBOOT) {
        const bool is_trim = v->prompt == UI_PROMPT_TRIM;
        if (row == 0u) {
            text_append(l, is_trim ? "TRIM" : "REBOOT");
            text_append(r, is_trim ? "K2" : "K1");
        } else if (row == 1u) {
            if (v->prompt_holding) {
                text_append(l, "HOLDING ");
                text_u32(l, v->prompt_sec ? v->prompt_sec : 1u);
                text_append(l, "S");
            } else {
                text_append(l, is_trim ? "HOLD K2 3S TO LEVEL" : "HOLD K1 3S CONFIRM");
            }
        } else if (row == 2u) {
            if (v->prompt_holding) {
                text_append(l, is_trim ? "KEEP LEVEL" : "KEEP PARAMS");
            } else {
                text_append(l, "EXIT IN ");
                text_u32(l, v->prompt_sec ? v->prompt_sec : 1u);
                text_append(l, "S");
                text_append(r, "K3:ESC");
            }
        }
        return;
    }
    /* UI_PROMPT_RESULT */
    if (v->prompt_result == UI_RES_TRIM_OK) {
        if (row == 0u) { text_append(l, "TRIM"); text_append(r, "OK"); }
        else if (row == 1u) {
            text_append(l, "TRIM OK ");
            append_trim_ddeg(l, v->trim_cdeg[0]);
            text_append(l, " ");
            append_trim_ddeg(l, v->trim_cdeg[1]);
        } else if (row == 2u) text_append(l, "SAVED TO FLASH");
    } else if (v->prompt_result == UI_RES_TRIM_IMU || v->prompt_result == UI_RES_TRIM_MOVE ||
               v->prompt_result == UI_RES_TRIM_TILT) {
        if (row == 0u) { text_append(l, "TRIM"); text_append(r, "ERR"); }
        else if (row == 1u) text_append(l, v->prompt_result == UI_RES_TRIM_IMU ? "TRIM ERR:NO IMU" :
                                           v->prompt_result == UI_RES_TRIM_MOVE ? "TRIM ERR:MOVE" : "TRIM ERR:TILT");
        else if (row == 2u) text_append(l, v->prompt_result == UI_RES_TRIM_IMU ? "WAIT GYRO BIAS" :
                                           v->prompt_result == UI_RES_TRIM_MOVE ? "HOLD CRAFT STILL" : "LEVEL WITHIN 10D");
    } else if (v->prompt_result == UI_RES_BUSY) {
        if (row == 0u) text_append(l, "BUSY");
        else if (row == 1u) text_append(l, "STOP MOTORS FIRST");
        else if (row == 2u) text_append(l, "IDLE ONLY");
    } else if (v->prompt_result == UI_RES_REBOOTING) {
        if (row == 0u) text_append(l, "REBOOT");
        else if (row == 1u) text_append(l, "REBOOTING...");
        else if (row == 2u) text_append(l, "SETTINGS KEPT");
    } else {
        if (row == 0u) text_append(l, "TRIM");
        else if (row == 1u) text_append(l, "SAMPLING...");
    }
}

static bool is_hero_page(const struct oled_view *v, unsigned page)
{
    if (v->prompt != UI_PROMPT_NONE) return true;
    return (page == 0u && v->liftoff) || page == 1u || page == 2u || page == 3u;
}

static void hero_parts(const struct oled_view *v, unsigned page, unsigned row,
                       char left[22], char right[22])
{
    for (unsigned i = 0; i < 22u; ++i) { left[i] = 0; right[i] = 0; }
    struct text_buffer l = {left, 22u, 0};
    struct text_buffer r = {right, 22u, 0};
    if (v->prompt != UI_PROMPT_NONE) prompt_parts(v, row, &l, &r);
    else if (page == 0u) liftoff_parts(v, row, &l, &r);
    else if (page == 1u) power_parts(v, row, &l, &r);
    else if (page == 2u) sensor_parts(v, row, &l, &r);
    else if (page == 3u) link_parts(v, row, &l, &r);
}

static unsigned text_width_px(const char *s, unsigned scale)
{
    unsigned len = 0;
    while (s[len]) ++len;
    return len ? (len * 6u - 1u) * scale : 0u;
}

static void draw_right(struct oled_frame *frame, unsigned page, unsigned scale, const char *text)
{
    const unsigned width = text_width_px(text, scale);
    if (!width || width > OLED_WIDTH) return;
    oled_draw_text(frame, OLED_WIDTH - width, page, scale, text);
}

void oled_page_line(const struct oled_view *view, unsigned page, unsigned line, char out[22])
{
    for (unsigned i = 0; i < 22u; ++i) out[i] = 0;
    if (page >= OLED_VIEW_PAGES) page = 0;
    struct text_buffer t = {out, 22u, 0};
    if (is_hero_page(view, page)) {
        if (line >= 3u) return;
        char left[22], right[22];
        hero_parts(view, page, line, left, right);
        text_append(&t, left);
        if (right[0]) { text_append(&t, " "); text_append(&t, right); }
        return;
    }
    if (page == 0u) flight_line(view, line, &t);
    else help_line(line, &t);
}

void oled_render_page(struct oled_frame *frame, const struct oled_view *view, unsigned page)
{
    *frame = (struct oled_frame){0};
    if (page >= OLED_VIEW_PAGES) page = 0;
    if (is_hero_page(view, page)) {
        char left[22], right[22];
        hero_parts(view, page, 0u, left, right);
        oled_draw_text(frame, 0u, 0u, 2u, left);
        draw_right(frame, 0u, 2u, right);
        hero_parts(view, page, 1u, left, right);
        oled_draw_text(frame, 0u, 2u, 1u, left);
        draw_right(frame, 2u, 1u, right);
        hero_parts(view, page, 2u, left, right);
        oled_draw_text(frame, 0u, 3u, 1u, left);
        draw_right(frame, 3u, 1u, right);
        return;
    }
    for (unsigned line = 0; line < OLED_PAGES; ++line) {
        char text[22];
        oled_page_line(view, page, line, text);
        if (line == 0u) text[17] = 0; /* the page number keeps the last 3 columns */
        oled_draw_text(frame, 0u, line, 1u, text);
    }
    const char number[4] = {(char)('1' + page), '/', (char)('0' + OLED_VIEW_PAGES), 0};
    oled_draw_text(frame, 110u, 0u, 1u, number);
}
