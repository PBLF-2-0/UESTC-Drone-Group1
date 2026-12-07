#ifndef OLED_STATUS_H
#define OLED_STATUS_H

#include "motor_bench.h"
#include "oled.h"
#include "esc_power.h"

void oled_render_status(struct oled_frame *frame, const struct motor_bench *motor,
                        const struct esc_power_sample *power, uint8_t active_motors,
                        bool motor_fault, bool imu_valid, bool receiver_valid, uint8_t cells);

/* v3.5 128x32 OLED, five focused pages cycled by K3 (SW8) + interactive K1/K2 prompts:
 *  page 0 "home":
 *    - Lift off (view->liftoff, strictly 3 rows):
 *        pages 0..1 (scale=2 hero):  READY      76%  (state + 3S percent)
 *        page 2     (scale=1):       SWD UP   11.8V  (block/substate + pack V)
 *        page 3     (scale=1):       UP:MOVE MAX2.5M (SWA mode + REC/ceiling)
 *    - Legacy flight (view->live || view->warning, 4 lines + 1/5):
 *        S5 ALT SWA:UP / DEG: FLOW LOST / H 1.23M 11.8V 76% / REC 4 MIN LEFT
 *  page 1 "PWR"  (3 rows): 76% 11.8V / 3.93V/S 0.4A / 3S WARN3.5 LAND3.0
 *  page 2 "SENS" (3 rows): SENS OK / I+ R:0.04M B+ / F:Q210 M+ [VIB!]
 *  page 3 "LINK" (3 rows): RX OK BT+ / UP:MOVE SWD:UP / 115K REC:READY
 *  page 4 "HELP" (4 lines + 5/5): L:RX/BT R:CHK/SWD / K3:WAKE/PAGE K2:TRIM /
 *                                 K1:REBOOT HOLD 3S / USER:2S CLR M2-5:MOD
 *  prompt overlay (view->prompt != UI_PROMPT_NONE, 3 rows): TRIM / REBOOT / RESULT */
enum { OLED_REC_NONE, OLED_REC_READY, OLED_REC_ON, OLED_REC_EXPORT };
enum { OLED_RUN_FLYING, OLED_RUN_GROUND, OLED_RUN_TAKEOFF, OLED_RUN_LANDING, OLED_RUN_BATTERY,
       OLED_RUN_RC_LOSS, OLED_RUN_ENDED };
struct oled_view {
    /* page 0 */
    bool live, preview, liftoff, saving;
    uint8_t step;      /* flight ladder step 4..7, 0 unknown */
    uint8_t mode;      /* level flown (enum stage_mode 3..9), 0 none */
    uint8_t swa;       /* 0 down, 1 middle, 2 up, 3 no switch */
    uint8_t degrade;   /* enum stage_degrade */
    uint8_t run;       /* OLED_RUN_* */
    uint8_t warning;   /* latched enum ui_warning, 0 none */
    uint8_t lo_state, lo_craft_block, lo_swd_block, lo_swa_mode;
    uint16_t lo_ceiling_dm; /* HEIGHT_CEILING in dm (e.g. 25 = 2.5 m) */
    bool height_ok, pack_ok, percent_ok;
    int16_t height_cm;
    uint16_t pack_mv;
    uint8_t percent;
    uint8_t rec, rec_minutes;
    /* page 1 (PWR) */
    uint8_t cells;          /* 3 or 4 */
    bool current_ok;
    uint16_t current_ma;
    uint8_t warn_cell_dv;   /* BATTERY_WARN_CELL in 0.1 V (35 = 3.5 V, 0 = off) */
    uint8_t land_cell_dv;   /* BATTERY_LAND_CELL in 0.1 V (30 = 3.0 V, 0 = off) */
    /* page 2 (SENS) */
    uint16_t imu_hz;
    bool imu_ok, range_ok, baro_ok, flow_ok, mag_ok;
    uint16_t range_mm;
    uint8_t flow_quality, health; /* STAGE_FH_* */
    /* page 3 (LINK) */
    uint32_t baud;
    bool rx_ok, rx_held, swd_high, bt_ok;
    /* calibration & K1/K2 interactive prompt overlay */
    uint8_t cal_flags;            /* SENSOR_CAL_* stored */
    uint16_t accel_residual, mag_residual; /* micro-g, 0.1 permille */
    uint8_t accel_state, accel_faces, mag_state, mag_covered; /* open session (CAL_STATE_*) */
    uint32_t store_sequence;
    int16_t trim_cdeg[2];
    uint8_t prompt, prompt_result, prompt_sec; /* enum ui_prompt / ui_prompt_result */
    bool prompt_holding;
};
enum { OLED_VIEW_PAGES = 5 };
void oled_render_page(struct oled_frame *frame, const struct oled_view *view, unsigned page);
/* The text of one line (tests, diagnostics); 22 bytes with the terminator. */
void oled_page_line(const struct oled_view *view, unsigned page, unsigned line, char out[22]);

#endif
