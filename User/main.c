/* F401 v3.5. One motor task arbitrates the Bluetooth PID bench and the
 * receiver-driven stage controller. Board keys do not actuate motors.
 * Build-time options select motor output (DShot300 or 50 Hz PWM), receiver
 * (SBUS or PPM), and GY-87/GY-86 sampling (EXTI data-ready or I2C polling). */
#include "ucos_ii.h"
#include "integration_cfg.h"
#include "integration.h"
#include "usart1.h"
#include "app.h"
#include "board.h"
#include "control.h"
#include "motor_bench.h"
#include "motor_output.h"
#include "remote_bench.h"
#include "pid_trial.h"
#include "gyro_trace.h"
#include "motor_guard.h"
#include "stage_params.h"
#include "power_adc.h"
#include "stage_link.h"
#include "stage_math.h"
#include "stage_flow_diag.h"
#include "microtime.h"
#include "serial.h"
#include "i2c.h"
#include "hw_i2c.h"
#include "imu_rate.h"
#include "attitude_irq.h"
#include "gy87.h"
#include "delay.h"
#if RC_MODE_PPM
#include "ppm.h"
#else
#include "sbus.h"
#endif
#include "telemetry.h"
#include "mtf02.h"
#include "reg.h"
#include "attitude.h"
#include "gy86.h"
#include "sensor_cal.h"
#include "beeper.h"
#include "status_ui.h"
#include "platform_guard.h"
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
#include "board_flash.h"
#include "flight_recorder.h"
#include "board_settings.h"
#include "flash_log.h"
#include "stage_event_log.h"
#endif
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
#include "board_bench.h"
enum { BOARD_BENCH_PRIO = 12, BOARD_BENCH_STACK_WORDS = 192 };
static OS_STK board_bench_stack[BOARD_BENCH_STACK_WORDS] __attribute__((aligned(8)));
volatile struct esc_power_sample g_esc_power;
volatile uint32_t g_esc_power_tick, g_esc_power_samples;
#endif
#if defined(ENABLE_OLED) && ENABLE_OLED
#include "i2c3.h"
#include "oled_status.h"

enum { OLED_TASK_PRIO = 13, OLED_STACK_WORDS = 256 };
static OS_STK oled_stack[OLED_STACK_WORDS] __attribute__((aligned(8)));
static OS_EVENT *oled_event;
static volatile uint32_t oled_activity_tick;
volatile struct oled_diagnostics {
    uint32_t cycles, frames, pages, errors, last_error, max_flush_cycles, task_error;
    bool ready, sleeping;
} g_oled;
#endif
/* Task priorities (lower number runs first). Flash logging sits above
 * telemetry, board peripherals and OLED refresh to avoid ring starvation. */
enum { INPUT_PRIO = 5, MOTOR_PRIO = 6, SENSOR_PRIO = 7, SBUS_PRIO = 8, MTF02_PRIO = 9,
       FLASH_PRIO_SLOT = 10, BLUETOOTH_PRIO = 11 };
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
_Static_assert((int)FLASH_PRIO_SLOT == (int)BOARD_FLASH_PRIO, "Flash task priority slot");
#endif
static OS_STK input_stack[256] __attribute__((aligned(8)));
/* 768 words provides headroom for estimator stack usage plus FPU context. */
enum { MOTOR_STACK_WORDS=768 };
static OS_STK motor_stack[MOTOR_STACK_WORDS] __attribute__((aligned(8)));
static OS_STK rc_stack[256] __attribute__((aligned(8)));
static OS_STK sensor_stack[384] __attribute__((aligned(8)));
enum { BLUETOOTH_STACK_WORDS = 448 };
static OS_STK bluetooth_stack[BLUETOOTH_STACK_WORDS] __attribute__((aligned(8)));
#if ENABLE_USART6
enum { MTF02_STACK_WORDS = 384 };
static OS_STK mtf02_stack[MTF02_STACK_WORDS] __attribute__((aligned(8)));
#endif
static OS_EVENT *attitude_event;
/* v3.2 (parameter 124, CONTROL_TRIGGER = 1): the sensor task posts this after it
 * publishes a new IMU sample, and the motor task waits on it (at most
 * MOTOR_OUTPUT_PERIOD_MS, so the link and the bench are still served every
 * 2 ms) instead of sleeping 2 ms: the control then runs on the sample at once.
 * With 0 the motor task polls as in v3.1. */
static OS_EVENT *control_event;
volatile struct remote_bench g_remote_bench;
static volatile bool ch8_stop_enabled;
static struct pid_imu pid_imu;
/* All settings, estimator state, and stage output belong to the motor task. */
static struct stage_link flight;
static struct stage_reader flight_reader;
static char flight_reply[STAGE_REPLY_MAX];
static volatile uint32_t last_stage_query;
static volatile bool have_stage_query;
/* Learned hover thrust hook (overridden by stage_control.c). */
float stage_hover_learned(const struct stage_controller *c);
__attribute__((weak)) float stage_hover_learned(const struct stage_controller *c) { return c->cfg.hover; }
/* Sensor calibrations (ACAL/MCAL): the motor task owns the sessions and the
 * stored values; the sensor task takes a copy for the attitude filter when
 * the generation changes. */
static struct cal_session cal;
static struct sensor_calibration sensor_cal_shared;
static volatile uint32_t sensor_cal_generation;
/* 电机任务每周期写（发电机指令之前），传感器任务据此决定能否静止更新零偏；初值为保持。 */
static volatile bool attitude_bias_hold = true;
/* Published by the sensor task with every IMU sample (critical section):
 * the raw accelerometer and the 1 s vibration statistics. */
static struct imu_extra {
    int16_t accel[3];
    int16_t temperature_raw; /* MPU6050 TEMP_OUT of the sample */
    float vib[3];      /* m/s^2 standard deviation, last full second */
    uint32_t clip;     /* samples at full scale since boot */
    uint32_t tick;
} imu_extra;
static struct beeper beeper;
/* Latency histogram windows (100 us bins up to 6.3 ms):
 * control latency = IMU data-ready edge -> DShot frame start;
 * read latency = edge -> sample read and fused. Published at 1 Hz in line H. */
struct timing_stats { uint32_t count, sum_us, max_us; uint16_t bins[64]; };
static struct timing_stats lat_control, lat_read;
static void timing_add(struct timing_stats *s, uint32_t cycles)
{
    const uint32_t us = cycles / (BOARD_CPU_HZ / 1000000u);
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    ++s->count; s->sum_us += us;
    if (us > s->max_us) s->max_us = us;
    const uint32_t bin = us / 100u;
    if (s->bins[bin < 63u ? bin : 63u] < UINT16_MAX) ++s->bins[bin < 63u ? bin : 63u];
    OS_EXIT_CRITICAL();
}
/* count, mean us, 99th percentile us (upper bin edge), max us; resets the window. */
static void timing_take(struct timing_stats *s, uint32_t out[4])
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const struct timing_stats t = *s;
    *s = (struct timing_stats){0};
    OS_EXIT_CRITICAL();
    out[0] = t.count; out[1] = t.count ? t.sum_us / t.count : 0u; out[3] = t.max_us; out[2] = 0u;
    uint32_t seen = 0;
    for (unsigned i = 0; t.count && i < 64u; ++i) {
        seen += t.bins[i];
        if (seen * 100u >= t.count * 99u) { out[2] = i < 63u ? (i + 1u) * 100u : t.max_us; break; }
    }
}
/* DWT stamp of the IMU sample the control loop consumed last (sample_stage). */
static uint32_t consumed_sample_cycles;
/* For the type-8 record row: longest interval between two consumed samples
 * and how many, since the previous row (motor task only). */
static struct { uint32_t gap_max_cycles, samples; bool have; } diag_imu;
/* IMU chips that lost power and restarted in flight (PWR_MGMT_1 read 0x40). */
static volatile uint32_t g_imu_power_resets;
static inline bool rc_is_failsafe(const struct rc_snapshot *rc)
{
#if RC_MODE_PPM
    (void)rc;
    return false;
#else
    return (rc->sbus_flags & SBUS_FAILSAFE) != 0u;
#endif
}
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
static void record_stage_transition(uint32_t now,bool pilot_takeover)
{
    static struct stage_log_state previous;
    const struct stage_controller *controller=&flight.control;
    const struct stage_input *input=&flight.input;
    const uint8_t flags=(controller->preview?1u:0u)|(controller->rc_loss?2u:0u)|
        (controller->loss_ramp?4u:0u)|(input->height_ok?8u:0u)|(input->xy_ok?16u:0u)|
        (input->rc_ok?32u:0u);
    const struct stage_log_state next={controller->active?(uint8_t)controller->mode:0,
        (uint8_t)flight.reason,flags};
    if (stage_event_change(previous,next)) {
        const bool takeover=pilot_takeover && previous.mode>STAGE_MANUAL && next.mode==STAGE_MANUAL &&
                            next.reason==STAGE_OK;
        struct stage_log_event e={.ms=now,.from=previous.mode,.to=next.mode,
            .reason=takeover?STAGE_LOG_TAKEOVER:next.reason,.flags=flags,.receiver=RC_ACTIVE_PROTOCOL,
            .height_mm=input->height_ok && input->height>=0.f && input->height<=10.f ?
                       (uint16_t)(input->height*1000.f+.5f):UINT16_MAX,
            .collective=(uint16_t)(controller->output.collective*1000.f+.5f),
            .vin_mv=now-g_esc_power_tick<=200u && (g_esc_power.flags&ESC_VIN_VALID) ?
                    g_esc_power.vin_prot_mv:0};
        /* Requested per-motor output at the transition. A preview does not
         * issue DShot, even when its calculated motor requests are nonzero. */
        for(unsigned i=0;i<4u;i++) if(!controller->preview && controller->output.motors[i])
            e.motors|=(uint8_t)(1u<<i);
        board_flash_stage_event(&e);
    }
    previous=next;
}
#else
static inline void record_stage_transition(uint32_t now,bool takeover) { (void)now; (void)takeover; }
#endif
volatile struct app_observation g_app;
volatile struct motor_bench g_motor;
volatile uint32_t g_motor_updates;
volatile struct sensor_snapshot g_sensor;
volatile struct rc_snapshot g_rc;
volatile struct integration_diagnostics g_integration;
volatile uint32_t g_boot_reset_flags;
volatile enum attitude_mag g_attitude_mag;
volatile enum attitude_baro g_attitude_baro;
volatile uint8_t g_battery_cells = 3;
/* Peripheral preferences (board_settings.h), kept with the other settings. */
static volatile uint8_t led_brightness = LED_BRIGHTNESS_AUTO, led_indicators = LED_SHOW_ALL,
                        screen_timeout = SCREEN_TIMEOUT_DEFAULT;
/* Debounced keys: 1 USER (B1), 2 SW6, 4 SW7, 8 SW8 (status_ui.h). */
static volatile uint8_t board_keys;
/* v3.5 screen, status LEDs and K1/K2/K3 prompts (status_ui.h). The input task
 * runs the debounced key state machine; the motor task executes idle-gated
 * level trim / soft reboot, drives all 8 WS2812 LEDs and fills ui_view. */
static volatile uint8_t ui_page, ui_clear_count;
static volatile uint8_t ui_trim_req, ui_reboot_req, ui_result_seq, ui_result_code;
static volatile bool ui_idle;
static struct ui_prompt_snap { uint8_t prompt, result, sec; bool holding; } ui_prompt_shared;
static volatile uint16_t ui_imu_hz;              /* bluetooth task, 1 Hz */
static volatile uint32_t ui_baud = BLUETOOTH_BAUD; /* USART1 rate in use */
#if defined(ENABLE_OLED) && ENABLE_OLED
static struct oled_view ui_view;                 /* motor task writes, OLED task copies */
#endif
volatile uint8_t g_attitude_preview = REMOTE_PREVIEW_OFF;
volatile uint32_t g_fusion_updates, g_fusion_max_cycles, g_fusion_total_cycles;
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
void board_flash_snapshot(struct flash_log_record *record)
{
    OS_CPU_SR cpu_sr;
    const uint32_t now = OSTimeGet();
    OS_ENTER_CRITICAL();
    record->uptime_ms = now;
    record->reset_flags = g_boot_reset_flags;
    record->panic_code = g_app.error;
    record->cfsr = g_app.fault_cfsr;
    record->hfsr = g_app.fault_hfsr;
    record->input_count = g_app.button_samples;
    record->motor_count = g_motor_updates;
#if defined(ENABLE_OLED) && ENABLE_OLED
    record->oled_count = g_oled.cycles;
#endif
    record->motor_mask = motor_output_active_mask();
    record->dshot_errors = motor_output_errors();
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
    if (now - g_esc_power_tick <= 200u && (g_esc_power.flags & ESC_VIN_VALID)) {
        record->vdda_mv = g_esc_power.vdda_mv;
        record->vin_mv = g_esc_power.vin_prot_mv;
    } else {
        record->vdda_mv = 0u;
        record->vin_mv = 0u;
    }
#endif
    OS_EXIT_CRITICAL();
}
#endif
void app_panic(uint32_t code)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    (void)cpu_sr;
    motor_output_stop();
    g_app.error=code;
    g_app.fault_cfsr=MMIO32(0xe000ed28);
    g_app.fault_hfsr=MMIO32(0xe000ed2c);
    board_led_write(false);
    /* Record fault code and registers in .noinit before resetting; live arming
     * stays blocked until acknowledged. */
    platform_fault(code, 0);
}
static void wait_period(uint32_t *next, uint32_t period)
{
    *next+=period;
    int32_t remaining=(int32_t)(*next-OSTimeGet());
    if (remaining>0) OSTimeDly((uint16_t)remaining);
    else { *next=OSTimeGet(); OSTimeDly(1); }
}
static uint32_t screen_active_ms(void)
{
    static const uint32_t active[4] = {30000u, 60000u, 300000u, 0u}; /* 0: always on */
    return active[screen_timeout & 3u];
}
/* Any key press, a remote wake or a new timeout counts as screen activity. */
static void screen_activity(void)
{
#if defined(ENABLE_OLED) && ENABLE_OLED
    oled_activity_tick = OSTimeGet();
    (void)OSSemPost(oled_event);
#endif
}
static void apply_peripherals(void)
{
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
    board_bench_led_config(led_brightness, led_indicators);
#endif
}

static void input_task(void *arg)
{
    struct button_filter filters[MOTOR_BENCH_CHANNELS] = {0};
    struct ui_keys keys = {0};
    uint8_t seen_result = 0u;
    (void)arg;
    OS_CPU_SysTickInitFreq(BOARD_CPU_HZ);
    for (;;) {
        const uint8_t raw = board_motor_keys();
        uint8_t stable = 0;
        for (unsigned key = 0; key < MOTOR_BENCH_CHANNELS; ++key) {
            const uint8_t bit = (uint8_t)(1u << key);
            if (button_sample(&filters[key], (raw & bit) != 0u)) ++g_app.button_presses;
            if (filters[key].stable) stable |= bit;
        }
        const uint32_t now = OSTimeGet();
        if (ui_result_seq != seen_result) {
            seen_result = ui_result_seq;
            ui_keys_set_result(&keys, ui_result_code, now);
            screen_activity();
        }
#if defined(ENABLE_OLED) && ENABLE_OLED
        const bool sleeping = g_oled.sleeping;
#else
        const bool sleeping = false;
#endif
        /* v3.5 keys: K3 (SW8) wake->home / cycle 5 pages / exit prompt;
         * K2 (SW7) two-stage level trim; K1 (SW6) two-stage soft reboot;
         * USER held 2 s clears latched warnings. */
        const unsigned act = ui_keys_step(&keys, stable, now, sleeping, ui_idle);
        if (act & UI_ACT_CLEAR) ui_clear_count = (uint8_t)(ui_clear_count + 1u);
        if (act & UI_ACT_TRIM) ui_trim_req = (uint8_t)(ui_trim_req + 1u);
        if (act & UI_ACT_REBOOT) ui_reboot_req = (uint8_t)(ui_reboot_req + 1u);
#if defined(ENABLE_OLED) && ENABLE_OLED
        if (act & (UI_ACT_HOME | UI_ACT_NEXT | UI_ACT_PREV))
            ui_page = (uint8_t)ui_page_after(ui_page, act);
        const struct ui_prompt_snap snap = {
            .prompt = keys.prompt, .result = keys.result,
            .sec = ui_keys_countdown_s(&keys, now), .holding = keys.holding
        };
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        ui_prompt_shared = snap;
        OS_EXIT_CRITICAL();
        if (act) screen_activity();
#endif
        ++g_app.button_samples;
        g_integration.external_keys = stable >> 1;
        board_keys = stable;
        OSTimeDly(BUTTON_SAMPLE_MS);
    }
}

/* Hands the stored calibration to the sensor task (attitude filter). */
static void publish_calibration(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    sensor_cal_shared=cal.stored;
    ++sensor_cal_generation;
    OS_EXIT_CRITICAL();
}

#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
/* Settings persistence, motor task only. The live values stay where they are
 * used (flight.setup, PID gains, CH8, cells); every 100 ms they are packed and
 * compared with the last stored copy. A change that has been stable for 400 ms
 * is written by the flash task while nothing is running. */
static struct {
    uint32_t stored, seen, sent; /* CRC-32 of the packed payloads */
    uint32_t generation, changed_ms, next_ms;
    bool ready, waiting;
} keep;
static struct board_settings keep_snapshot; /* boot copy, then the live values */
static uint8_t keep_packed[SETTINGS_PAYLOAD];
static void keep_settings(uint32_t now,bool idle)
{
    if(!keep.ready) {
        uint8_t source; uint32_t sequence;
        if(!board_flash_settings_boot(&keep_snapshot,&source,&sequence)) return;
        const struct board_settings *boot=&keep_snapshot;
        flight.setup=boot->setup;
        for(unsigned axis=0;axis<3u;axis++)
            (void)pid_trial_set_gains(axis,boot->gains[3u*axis],boot->gains[3u*axis+1u],boot->gains[3u*axis+2u]);
        ch8_stop_enabled=boot->ch8_stop;
        g_battery_cells=boot->cells;
        led_brightness=boot->led_brightness; led_indicators=boot->led_indicators;
        screen_timeout=boot->screen_timeout;
        for(unsigned i=0;i<STAGE_PARAM_COUNT;i++) g_stage_param[i]=boot->param[i];
        stage_params_apply();
        cal.stored=boot->cal;
        publish_calibration();
        apply_peripherals();
        flight.store=(struct stage_store){.source=source,.sequence=sequence};
        board_settings_pack(boot,keep_packed);
        keep.stored=keep.seen=board_settings_crc(keep_packed,SETTINGS_PAYLOAD);
        keep.ready=true; keep.next_ms=now;
        return;
    }
    if(keep.waiting) {
        uint16_t result; uint32_t sequence;
        if(board_flash_settings_done(keep.generation,&result,&sequence)) {
            keep.waiting=false;
            flight.store.result=result;
            if(result==FLASH_OK) {
                keep.stored=keep.sent;
                flight.store.sequence=sequence; flight.store.source=SETTINGS_STORED;
            } else keep.changed_ms=now+2600u; /* retry in about three seconds */
        }
    }
    /* Pack settings and compute CRC only while idle to avoid adding latency
     * to the active flight control loop. */
    if(!idle) return;
    if((int32_t)(now-keep.next_ms)<0) return;
    keep.next_ms=now+100u;
    keep_snapshot=(struct board_settings){.setup=flight.setup,.ch8_stop=ch8_stop_enabled,.cells=g_battery_cells,
        .led_brightness=led_brightness,.led_indicators=led_indicators,.screen_timeout=screen_timeout};
    for(unsigned i=0;i<9u;i++) keep_snapshot.gains[i]=pid_trial_get_gain(i);
    for(unsigned i=0;i<STAGE_PARAM_COUNT;i++) keep_snapshot.param[i]=g_stage_param[i];
    keep_snapshot.cal=cal.stored;
    board_settings_pack(&keep_snapshot,keep_packed);
    const uint32_t crc=board_settings_crc(keep_packed,SETTINGS_PAYLOAD);
    if(crc!=keep.seen) { keep.seen=crc; keep.changed_ms=now; }
    const bool pending=keep.seen!=keep.stored;
    if(pending && !keep.waiting && idle && (int32_t)(now-keep.changed_ms)>=400) {
        keep.sent=keep.seen;
        keep.waiting=true;
        board_flash_settings_request(keep_packed,++keep.generation);
    }
    flight.store.pending=pending || keep.waiting;
}
static inline bool settings_ready(void) { return keep.ready; }
static inline bool settings_busy(void) { return flight.store.pending || keep.waiting; }
static inline bool settings_saving(void) { return keep.waiting; }
#else
static inline void keep_settings(uint32_t now,bool idle) { (void)now; (void)idle; }
static inline bool settings_ready(void) { return true; }
static inline bool settings_busy(void) { return false; }
static inline bool settings_saving(void) { return false; }
#endif

static enum remote_stop_reason supply_reason(uint32_t now,const struct esc_power_sample *power,
    uint32_t power_tick,uint32_t power_count,bool running)
{
    static struct supply_guard guard;
    return supply_guard_reason(&guard,now,now-power_tick,power_count,power->flags,power->vin_prot_mv,running);
}

/* Low battery in a live run: stage_battery_check (System/stage_link.c) filters
 * the cell voltage (BATTERY_FILTER_MS) and holds off the take-off surge. */

static enum remote_stop_reason motor_guard_reason(uint32_t now,uint32_t boot,enum remote_stop_reason supply)
{
    if (now-boot<MOTOR_ARM_MS || !g_pid_archive_ready || !settings_ready() ||
        g_board_clock.source==BOARD_CLOCK_HSI_ONLY || !platform_live_allowed() ||
        (pid_trial_busy() && !pid_trial_power_active())) return REMOTE_NOT_READY;
    if (g_battery_cells!=3u) return REMOTE_MODE_CHANGED;
    if (motor_output_fault()) return REMOTE_IO_FAULT; /* retried single errors only count */
    if (!pid_imu.valid || now-pid_imu.tick>PID_POWER_IMU_MAX_AGE_MS) return REMOTE_IMU_LOST;
    return supply;
}

static void record_pid_stop_inputs(uint32_t now)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const struct esc_power_sample power=g_esc_power;
    const uint32_t tick=g_esc_power_tick;
    now=OSTimeGet();
    OS_EXIT_CRITICAL();
    pid_trial_stop_observation(now-tick,power.flags,power.vin_prot_mv,motor_output_errors());
}

/* PERI reply values, see stage_link.h. */
static void peripheral_status(uint32_t now, int32_t v[STAGE_PERI_VALUES])
{
    for (unsigned i = 0; i < STAGE_PERI_VALUES; ++i) v[i] = 0;
    v[0] = board_keys;
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
    v[1] = (int32_t)g_board_bench.light_adc; v[2] = (int32_t)board_bench_led_level();
    v[3] = (int32_t)g_board_bench.rgb_result; v[4] = (int32_t)g_board_bench.rgb_errors;
    v[5] = (int32_t)g_board_bench.rgb7_color; v[6] = (int32_t)g_board_bench.rgb8_color;
    for (unsigned m = 0; m < 4u; ++m) v[7u + m] = (int32_t)g_board_bench.motor_rgb[m];
    v[11] = (int32_t)g_board_bench.buzzer_state;
    v[14] = board_bench_led_testing();
#endif
#if defined(ENABLE_OLED) && ENABLE_OLED
    const uint32_t left = oled_active_remaining_for(now, oled_activity_tick, screen_active_ms());
    v[12] = g_oled.sleeping ? 2 : g_oled.ready ? 1 : g_oled.errors ? 3 : 0;
    v[13] = left == UINT32_MAX ? -1 : (int32_t)((left + 999u) / 1000u);
#else
    (void)now;
#endif
    v[15] = (int32_t)(led_brightness | (uint32_t)led_indicators << 4 | (uint32_t)screen_timeout << 8);
    /* v3.1: beeper events for the station's banner: patterns started by an
     * event (counter), the last one (enum beep_pattern), repeats running. */
    v[16] = beeper.count; v[17] = beeper.last; v[18] = beeper.repeat;
}

/* Latest observation handed to the estimator (record rows 4/5), and the
 * full-scale accelerometer count when the current run started. */
static struct stage_observation last_obs;
static uint32_t run_clip_base;
static uint16_t run_clip(void)
{
    const uint32_t c=imu_extra.clip-run_clip_base;
    return (uint16_t)(c>65535u?65535u:c);
}
static uint8_t beep_of(uint16_t events)
{
    return events&STAGE_EV_CRASH ? BEEP_CRASH : events&STAGE_EV_RC_LOSS ? BEEP_RC_LOSS :
           events&STAGE_EV_STEPPED ? BEEP_STEPPED : events&(STAGE_EV_BATTERY_LAND|STAGE_EV_BATTERY_WARN) ? BEEP_BATTERY :
           events&STAGE_EV_DEGRADE ? BEEP_DEGRADE : events&STAGE_EV_RECOVER ? BEEP_RECOVER : BEEP_NONE;
}

#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
/* On-board flight recorder (flight_recorder.h, row format 4). Motor task only:
 * a run starts when the stage controller becomes active (preview or live);
 * every 20 ms a type-1 and a type-4 row, and in turn one of type 2, 3 or 5
 * (10 Hz each); a type-6 row per controller event. Recording continues for
 * one second after the controller stops so the aftermath is kept too. */
static struct { bool on; uint32_t start_ms, next_ms, until_ms; unsigned count; uint8_t reason; } rec;

static int16_t clamp16(float v) { return (int16_t)(v > 32767.f ? 32767 : v < -32768.f ? -32768 : (int)(v + (v >= 0 ? .5f : -.5f))); }
static uint32_t rec_imu_resets, rec_i2c_errors; /* at the run start / previous type-8 row */
static uint16_t rec_flow_gated; /* flow_gate_count at the previous type-5 row (v3.5) */
static uint32_t i2c_errors(void) { return g_i2c.nacks + g_i2c.timeouts + g_i2c.stuck + g_i2c.bus_errors; }
static uint8_t clamp8(float v) { return (uint8_t)(v > 255.f ? 255 : v < 0.f ? 0 : (int)(v + .5f)); }
static int8_t clamp_s8(float v) { return (int8_t)(v > 127.f ? 127 : v < -127.f ? -127 : (int)(v + (v >= 0 ? .5f : -.5f))); }
static void put_s16(uint8_t *p, int16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)((uint16_t)v >> 8); }

static void record_begin(uint32_t now)
{
    const struct stage_controller *c = &flight.control;
    struct flight_rec_start start = {.mode = (uint8_t)c->mode, .preview = c->preview ? 1u : 0u, .cells = g_battery_cells,
        .hover_permille = (uint16_t)clamp16(c->cfg.hover * 1000.f), .ground_mm = (uint16_t)clamp16(c->cfg.ground_height * 1000.f),
        .trim_cdeg = {flight.setup.trim_cdeg[0], flight.setup.trim_cdeg[1]}};
    for (unsigned i = 0; i < 3u; ++i) {
        start.gains[3u * i] = (uint16_t)clamp16(c->cfg.rate[i].kp * 1000.f);
        start.gains[3u * i + 1u] = (uint16_t)clamp16(c->cfg.rate[i].ki * 1000.f);
        start.gains[3u * i + 2u] = (uint16_t)clamp16(c->cfg.rate[i].kd * 1000.f);
    }
    start.reset_cause = g_platform.cause; start.reset_unconfirmed = g_platform.ack_pending;
    start.bor_bits = g_platform.bor_bits; start.clock_source = g_board_clock.source;
    start.imu_power_resets = (uint8_t)(g_imu_power_resets > 255u ? 255u : g_imu_power_resets);
    rec_imu_resets = g_imu_power_resets; rec_i2c_errors = i2c_errors();
    rec_flow_gated = flight.estimator.flow_gate_count;
    int32_t tune[4] = {0};
    if (stage_tune_read(&flight.setup.tuning, STAGE_MANUAL, tune) >= 2u) {
        start.manual_tune[0] = (uint16_t)tune[0]; start.manual_tune[1] = (uint16_t)tune[1];
    }
    rec.on = flight_rec_begin(&start, now);
    rec.start_ms = rec.next_ms = now;
    rec.until_ms = 0;
    rec.count = 0;
}

static void record_rows(uint32_t now, const uint16_t commands[4])
{
    const struct stage_input *in = &flight.input;
    const struct stage_controller *c = &flight.control;
    const struct stage_output *o = &c->output;
    const float cdeg = 5729.578f, ddeg = 572.958f;
    const uint16_t t = (uint16_t)(now - rec.start_ms);
    uint8_t row[FLIGHT_REC_ROW] = {0};
    row[0] = 1u;
    row[1] = (uint8_t)((c->active ? (unsigned)c->mode & 15u : 0u) | ((unsigned)flight.reason & 15u) << 4);
    row[2] = (uint8_t)t; row[3] = (uint8_t)(t >> 8);
    for (unsigned i = 0; i < 3u; ++i) {
        put_s16(row + 4 + 2u * i, clamp16(in->angle[i] * cdeg));
        put_s16(row + 10 + 2u * i, clamp16(in->rate[i] * ddeg));
    }
    put_s16(row + 16, clamp16(o->target_rate[0] * ddeg));
    put_s16(row + 18, clamp16(o->target_rate[1] * ddeg));
    row[20] = clamp8(in->throttle * 250.f);
    row[21] = clamp8(o->collective * 250.f);
    for (unsigned i = 0; i < 4u; ++i) row[22 + i] = (uint8_t)(commands[i] >> 3);
    /* Byte 26 is the height in cm here; the auxiliary row has millimetres. */
    row[26] = clamp8(in->height * 100.f);
    row[27] = (uint8_t)((in->imu_ok ? 1u : 0u) | (in->rc_ok ? 2u : 0u) | (in->height_ok ? 4u : 0u) |
        (in->xy_ok ? 8u : 0u) | (flight.arm_high ? 16u : 0u) | (c->preview ? 32u : 0u) |
        (o->saturated ? 64u : 0u) | (c->rc_loss ? 128u : 0u));
    flight_rec_row(row);
    {   /* Fusion row (format 4), 50 Hz: raw height sensors and the filter. */
        const struct stage_fusion *f = &flight.estimator.fusion;
        const struct stage_observation *ob = &last_obs;
        uint8_t fu[FLIGHT_REC_ROW] = {0};
        fu[0] = 4u;
        fu[1] = (uint8_t)((ob->range_valid ? 1u : 0u) | (ob->baro_valid ? 2u : 0u) | (ob->accel_valid ? 4u : 0u) |
            (in->height_ok ? 8u : 0u) | (c->active ? 16u : 0u) | (c->preview ? 32u : 0u));
        fu[2] = (uint8_t)t; fu[3] = (uint8_t)(t >> 8);
        const float slant = ob->slant_m * 1000.f, pa = ob->pressure_pa - 80000.f;
        const uint16_t s16 = ob->range_valid && slant >= 0.f && slant < 65535.f ? (uint16_t)slant : 0xffffu;
        const uint16_t p16 = ob->baro_valid ? (uint16_t)(pa < 0.f ? 0 : pa > 65534.f ? 65534 : (int)(pa + .5f)) : 0xffffu;
        fu[4] = (uint8_t)s16; fu[5] = (uint8_t)(s16 >> 8);
        fu[6] = (uint8_t)p16; fu[7] = (uint8_t)(p16 >> 8);
        put_s16(fu + 8, clamp16(f->accel_up * 1000.f));
        put_s16(fu + 10, clamp16(f->h * 1000.f));
        put_s16(fu + 12, clamp16(f->v * 1000.f));
        put_s16(fu + 14, clamp16(f->accel_bias * 1000.f));
        put_s16(fu + 16, clamp16(f->baro_offset * 100.f));
        put_s16(fu + 18, clamp16(f->range_innov * 1000.f));
        put_s16(fu + 20, clamp16(f->baro_innov * 1000.f));
        fu[22] = f->source; fu[23] = f->health;
        fu[24] = c->steptest.phase; fu[25] = c->steptest.kind;
        const uint32_t range_age = now - ob->range_ms, baro_age = (now - ob->baro_ms) / 10u;
        fu[26] = (uint8_t)(ob->range_valid && range_age < 255u ? range_age : 255u);
        fu[27] = (uint8_t)(ob->baro_valid && baro_age < 255u ? baro_age : 255u);
        flight_rec_row(fu);
    }
    const unsigned phase = rec.count++ % 5u;
    if (phase == 4u) {
        /* Horizontal, heading and vibration row (format 4), 10 Hz. */
        const struct stage_fusion *f = &flight.estimator.fusion;
        const struct stage_observation *ob = &last_obs;
        uint8_t hz[FLIGHT_REC_ROW] = {0};
        hz[0] = 5u;
        hz[1] = (uint8_t)((ob->flow_valid ? 1u : 0u) | (ob->mag_valid ? 2u : 0u) | (f->mag_ok ? 4u : 0u) |
            (in->xy_ok ? 8u : 0u) | (ob->flow_time_uncertain ? 16u : 0u) |
            (cal.stored.flags & SENSOR_CAL_ACCEL ? 32u : 0u) | (cal.stored.flags & SENSOR_CAL_MAG ? 64u : 0u));
        hz[2] = (uint8_t)t; hz[3] = (uint8_t)(t >> 8);
        put_s16(hz + 4, clamp16(ob->raw_x));
        put_s16(hz + 6, clamp16(ob->raw_y));
        put_s16(hz + 8, clamp16(f->hvx * 1000.f));
        put_s16(hz + 10, clamp16(f->hvy * 1000.f));
        put_s16(hz + 12, g_sensor.data.mag_x);
        put_s16(hz + 14, g_sensor.data.mag_y);
        put_s16(hz + 16, g_sensor.data.mag_z);
        float heading = f->mag_heading * 5729.578f;
        if (!(heading > -1e6f && heading < 1e6f)) heading = 0.f;
        while (heading < 0.f) heading += 36000.f;
        while (heading >= 36000.f) heading -= 36000.f;
        const uint16_t h16 = (uint16_t)heading;
        hz[18] = (uint8_t)h16; hz[19] = (uint8_t)(h16 >> 8);
        for (unsigned i = 0; i < 3u; ++i) hz[20u + i] = clamp8(f->vib[i] * 10.f);
        hz[23] = ob->flow_quality;
        hz[24] = (uint8_t)f->clip; hz[25] = (uint8_t)(f->clip >> 8);
        hz[26] = f->inject;
        /* v3.5: record per-frame flow_decision (bits 0..3) and gated-frame
         * delta since previous type-5 row (bits 4..7, capped at 15) in the
         * formerly zero byte 27 so post-flight review sees exact drop causes. */
        const uint16_t gnow = flight.estimator.flow_gate_count;
        const uint16_t gdelta = (uint16_t)(gnow - rec_flow_gated);
        rec_flow_gated = gnow;
        hz[27] = (uint8_t)((flight.estimator.flow_decision & 15u) | ((gdelta > 15u ? 15u : gdelta) << 4));
        flight_rec_row(hz);
        return;
    }
    if (phase == 2u) {
        /* Controller row (format 3), 10 per second: the targets and states
         * the outer loops act on, so every loop can be tuned from a flight. */
        uint8_t ctl[FLIGHT_REC_ROW] = {0};
        ctl[0] = 3u;
        ctl[1] = (uint8_t)((c->on_ground ? 1u : 0u) | (c->takeoff ? 2u : 0u) | (c->knob_caught ? 4u : 0u) |
            (c->planned ? 8u : 0u) | (c->holding ? 16u : 0u) | (c->braking ? 32u : 0u) |
            (o->heading_hold ? 64u : 0u) | (c->resume_mode ? 128u : 0u));
        ctl[2] = (uint8_t)t; ctl[3] = (uint8_t)(t >> 8);
        const float target_mm = o->height * 1000.f;
        const uint16_t th = (uint16_t)(target_mm < 0.f ? 0 : target_mm > 65535.f ? 65535 : (int)target_mm);
        ctl[4] = (uint8_t)th; ctl[5] = (uint8_t)(th >> 8);
        put_s16(ctl + 6, clamp16(o->climb * 1000.f));
        put_s16(ctl + 8, clamp16(c->climb_integral * 10000.f));
        put_s16(ctl + 10, clamp16(o->vx * 1000.f));
        put_s16(ctl + 12, clamp16(o->vy * 1000.f));
        put_s16(ctl + 14, clamp16(o->roll * cdeg));
        put_s16(ctl + 16, clamp16(o->pitch * cdeg));
        put_s16(ctl + 18, clamp16(c->wind_x * 10000.f));
        put_s16(ctl + 20, clamp16(c->wind_y * 10000.f));
        put_s16(ctl + 22, clamp16(c->x_ref * 100.f));
        put_s16(ctl + 24, clamp16(c->y_ref * 100.f));
        put_s16(ctl + 26, clamp16(c->yaw_ref * cdeg));
        flight_rec_row(ctl);
        return;
    }
    if (phase == 1u) {
        /* Diagnostics row (type 8), 10 Hz: rate PID P/I/D terms, IMU die
         * temperature, I2C error count and control IMU sample timing. */
        uint8_t dg[FLIGHT_REC_ROW] = {0};
        dg[0] = FLIGHT_REC_ROW_DIAG;
        const uint32_t errors = i2c_errors();
        dg[1] = (uint8_t)((in->imu_ok ? 1u : 0u) | (g_imu_power_resets != rec_imu_resets ? 2u : 0u) |
                          (errors != rec_i2c_errors ? 4u : 0u));
        rec_i2c_errors = errors;
        dg[2] = (uint8_t)t; dg[3] = (uint8_t)(t >> 8);
        for (unsigned i = 0; i < 3u; ++i) {
            const struct rate_pid *pid = &c->pid[i];
            put_s16(dg + 4 + 2u * i, clamp16(pid->gains.kp * (o->target_rate[i] - in->rate[i]) * 10000.f));
            put_s16(dg + 10 + 2u * i, clamp16(pid->integral * 10000.f));
            put_s16(dg + 16 + 2u * i, clamp16(-pid->gains.kd * pid->derivative * 10000.f));
        }
        put_s16(dg + 22, clamp16((float)imu_extra.temperature_raw * (100.f / 340.f) + 3653.f));
        dg[24] = (uint8_t)errors; dg[25] = (uint8_t)(errors >> 8);
        const uint32_t gap_ticks = diag_imu.gap_max_cycles / (BOARD_CPU_HZ / 10000u);
        dg[26] = (uint8_t)(gap_ticks > 255u ? 255u : gap_ticks);
        dg[27] = (uint8_t)(diag_imu.samples > 255u ? 255u : diag_imu.samples);
        diag_imu.gap_max_cycles = 0; diag_imu.samples = 0;
        flight_rec_row(dg);
        return;
    }
    if (phase) return;
    uint8_t aux[FLIGHT_REC_ROW] = {0};
    aux[0] = 2u;
    aux[1] = (uint8_t)((in->xy_recovering ? 1u : 0u) | (in->baro_aided ? 2u : 0u) | (c->braking ? 4u : 0u) |
        (c->holding ? 8u : 0u) | (c->heading_hold ? 16u : 0u) | (c->height_hold ? 32u : 0u) |
        (c->loss_ramp ? 64u : 0u) | (c->on_ground ? 128u : 0u));
    aux[2] = (uint8_t)t; aux[3] = (uint8_t)(t >> 8);
    uint32_t vin = 0;
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
    if (now - g_esc_power_tick <= 200u && (g_esc_power.flags & ESC_VIN_VALID)) vin = g_esc_power.vin_prot_mv;
#endif
    aux[4] = (uint8_t)vin; aux[5] = (uint8_t)(vin >> 8);
    const float height_mm = in->height * 1000.f;
    const uint16_t h = (uint16_t)(height_mm < 0.f ? 0 : height_mm > 65535.f ? 65535 : (int)height_mm);
    aux[6] = (uint8_t)h; aux[7] = (uint8_t)(h >> 8);
    put_s16(aux + 8, clamp16(in->climb * 1000.f));
    put_s16(aux + 10, clamp16(in->vx * 1000.f));
    put_s16(aux + 12, clamp16(in->vy * 1000.f));
    put_s16(aux + 14, clamp16(in->x * 100.f));
    put_s16(aux + 16, clamp16(in->y * 100.f));
    aux[18] = (uint8_t)clamp_s8(in->right * 125.f);
    aux[19] = (uint8_t)clamp_s8(in->forward * 125.f);
    aux[20] = (uint8_t)clamp_s8(in->yaw * 125.f);
    const uint32_t motor_errors = motor_output_errors();
    aux[21] = (uint8_t)(motor_errors > 255u ? 255u : motor_errors);
    put_s16(aux + 22, clamp16(o->target_rate[2] * ddeg));
    put_s16(aux + 24, clamp16(in->lift * 1000.f)); /* row format 2; the knob is row byte 20 */
    put_s16(aux + 26, clamp16(o->collective * 1000.f));
    flight_rec_row(aux);
}

/* One type-6 row per controller event (row format 4). */
static void record_event(uint32_t now, uint16_t events)
{
    if (!rec.on || !events) return;
    const struct stage_controller *c = &flight.control;
    const struct stage_input *in = &flight.input;
    const struct stage_fusion *f = &flight.estimator.fusion;
    const uint32_t t = now - rec.start_ms;
    uint8_t ev[FLIGHT_REC_ROW] = {0};
    ev[0] = 6u; ev[1] = (uint8_t)events;
    ev[2] = (uint8_t)t; ev[3] = (uint8_t)(t >> 8);
    ev[4] = (uint8_t)t; ev[5] = (uint8_t)(t >> 8); ev[6] = (uint8_t)(t >> 16); ev[7] = (uint8_t)(t >> 24);
    ev[8] = c->active ? (uint8_t)c->mode : 0u; ev[9] = (uint8_t)flight.reason;
    ev[10] = (uint8_t)flight.target; ev[11] = flight.has_switch ? flight.level : 3u;
    ev[12] = f->source; ev[13] = f->health;
    ev[14] = c->steptest.kind; ev[15] = c->steptest.phase; ev[16] = c->steptest.abort_reason;
    ev[17] = beep_of(events);
    const float height_mm = in->height * 1000.f;
    const uint16_t h = (uint16_t)(!in->height_ok || height_mm < 0.f ? 0 : height_mm > 65535.f ? 65535 : (int)height_mm);
    ev[18] = (uint8_t)h; ev[19] = (uint8_t)(h >> 8);
    put_s16(ev + 20, clamp16(in->climb * 1000.f));
    const uint16_t collective = (uint16_t)clamp16(c->output.collective * 1000.f);
    ev[22] = (uint8_t)collective; ev[23] = (uint8_t)(collective >> 8);
    uint32_t vin = 0;
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
    if (now - g_esc_power_tick <= 200u && (g_esc_power.flags & ESC_VIN_VALID)) vin = g_esc_power.vin_prot_mv;
#endif
    ev[24] = (uint8_t)vin; ev[25] = (uint8_t)(vin >> 8);
    ev[26] = (uint8_t)((in->rc_ok ? 1u : 0u) | (c->rc_loss ? 2u : 0u) | (c->on_ground ? 4u : 0u) | (c->land_request ? 8u : 0u) |
                       ((events & STAGE_EV_FLOW_DIVERGE) ? ((c->diverge_cause & 3u) << 4) : 0u));
    /* Events 256 and up (flow diverged, ground value, pre-arm warning, ...). */
    ev[27] = (uint8_t)(events >> 8);
    flight_rec_row(ev);
}

static void record_flight(uint32_t now, const uint16_t commands[4])
{
    if (rec.on && rec.until_ms && flight.control.active) { flight_rec_end(rec.reason, now); rec.on = false; }
    if (!rec.on && flight.control.active && !flight_rec_recording()) record_begin(now);
    if (!rec.on) return;
    if (!flight.control.active && !rec.until_ms) { rec.until_ms = now + 1000u; rec.reason = (uint8_t)flight.reason; }
    if ((int32_t)(now - rec.next_ms) >= 0) {
        rec.next_ms = (int32_t)(now - rec.next_ms) > 100 ? now + 20u : rec.next_ms + 20u;
        record_rows(now, commands);
    }
    if (rec.until_ms && (int32_t)(now - rec.until_ms) >= 0) { flight_rec_end(rec.reason, now); rec.on = false; }
}

_Static_assert((int)STAGE_FREC_VALUES == (int)FLIGHT_REC_INFO_VALUES && (int)STAGE_FREC_SUMMARY == (int)FLIGHT_REC_SUMMARY_VALUES &&
               (int)STAGE_FREC_LIST == (int)FLIGHT_REC_LIST, "FREC reply matches the recorder");
#else
static inline void record_flight(uint32_t now, const uint16_t commands[4]) { (void)now; (void)commands; }
static inline void record_event(uint32_t now, uint16_t events) { (void)now; (void)events; }
#endif

static bool remote_setting(struct remote_message request, struct remote_message *reply)
{
    if (request.token || request.stamp) return false;
    switch (request.kind) {
    case 'B':
        if (request.value && request.value != 3u && request.value != 4u) return false;
        if (request.value) g_battery_cells = request.value;
        *reply = (struct remote_message){.kind = 'b', .value = g_battery_cells};
        return true;
    case 'W':
        if (request.value > 2u) return false;
        if (request.value) ch8_stop_enabled = request.value == 2u;
        *reply = (struct remote_message){.kind = 'w', .value = ch8_stop_enabled ? 2u : 1u};
        return true;
    case 'J': /* RGB brightness: 1 automatic, 2..4 low/medium/high */
        if (request.value > LED_BRIGHTNESS_MAX + 1u) return false;
        if (request.value) { led_brightness = request.value - 1u; apply_peripherals(); }
        *reply = (struct remote_message){.kind = 'j', .value = led_brightness + 1u};
        return true;
    case 'M': /* RGB indicators: 0x80 | bits */
        if (request.value && (request.value & ~(0x80u | LED_SHOW_ALL)) != 0u) return false;
        if (request.value) { led_indicators = request.value & LED_SHOW_ALL; apply_peripherals(); }
        *reply = (struct remote_message){.kind = 'm', .value = 0x80u | led_indicators};
        return true;
    case 'O': /* screen timeout: 1..4 = 30 s, 60 s, 5 min, always on */
        if (request.value > SCREEN_TIMEOUT_ALWAYS + 1u) return false;
        if (request.value) { screen_timeout = request.value - 1u; screen_activity(); }
        *reply = (struct remote_message){.kind = 'o', .value = screen_timeout + 1u};
        return true;
#if defined(ENABLE_OLED) && ENABLE_OLED
    case 'P': /* wake the screen */
        if (request.value > 1u) return false;
        if (request.value) screen_activity();
        *reply = (struct remote_message){.kind = 'p', .value = g_oled.sleeping ? 0u : 1u};
        return true;
#endif
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
    case 'X': /* LED test: 1 end, 2..4 red/green/blue for 3 s; not while a motor turns */
        if (request.value > 4u) return false;
        if (request.value) {
            if (request.value > 1u && motor_output_active_mask()) return false;
            board_bench_led_test(request.value - 1u, OSTimeGet());
        }
        *reply = (struct remote_message){.kind = 'x', .value = board_bench_led_testing() + 1u};
        return true;
    case 'Z': /* one buzzer tone */
        if (request.value > 1u) return false;
        if (request.value && !board_bench_beep()) return false;
        *reply = (struct remote_message){.kind = 'z', .value = (uint8_t)(g_board_bench.buzzer_state + 1u)};
        return true;
#endif
    case 'C': /* confirm the reported reset cause (watchdog, fault, brown-out): 1 */
        if (request.value > 1u) return false;
        *reply = (struct remote_message){.kind = 'c', .value = request.value ? platform_acknowledge() : g_platform.ack_pending};
        return true;
    case 'V':
        if (request.value > REMOTE_PREVIEW_ATTITUDE) return false;
        if (request.value) g_attitude_preview = request.value;
        *reply = (struct remote_message){.kind = 'v', .value = g_attitude_preview,
                                        .stamp = REMOTE_PREVIEW_ATTITUDE};
        return true;
    default:
        return false;
    }
}

static struct stage_observation stage_observation(uint32_t now, struct stage_flow_config *flow)
{
    struct stage_observation obs={0};
    OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
    obs.baro_ms=g_sensor.good_tick[2];
    obs.baro_valid=(g_sensor.valid_mask&SENSOR_BARO)!=0 && now-obs.baro_ms<=500u;
    obs.pressure_pa=(float)g_sensor.data.pressure;
    const struct imu_extra imu=imu_extra;
    const bool imu_valid=(g_sensor.valid_mask&SENSOR_MPU)!=0;
    const int16_t mag_raw[3]={g_sensor.data.mag_x,g_sensor.data.mag_y,g_sensor.data.mag_z};
    obs.mag_ms=g_sensor.good_tick[1];
    obs.mag_valid=(g_sensor.valid_mask&SENSOR_MAG)!=0 && now-obs.mag_ms<150u;
    OS_EXIT_CRITICAL();
    /* v3.1 fusion inputs in the stage body axes forward, right, down (the
     * frame of the rates; stage_control.h): the GY-87 reads x forward, y left,
     * z up, so y and z change sign. Accelerometer: specific force in m/s^2
     * after ACAL (level and still: 0, 0, -9.81). Magnetometer: counts after
     * MCAL, same axes; valid only while an MCAL calibration is stored (an
     * uncalibrated field is worthless for heading). */
    {
        float g[3], a[3], m[3];
        for(unsigned i=0;i<3u;i++) g[i]=imu.accel[i]*(1.f/MPU6050_ACCEL_LSB_PER_G);
        sensor_cal_accel(&cal.stored,g,a);
        obs.accel[0]=a[0]*9.80665f; obs.accel[1]=-a[1]*9.80665f; obs.accel[2]=-a[2]*9.80665f;
        obs.accel_valid=imu_valid && now-imu.tick<=PID_POWER_IMU_MAX_AGE_MS;
        sensor_cal_mag(&cal.stored,mag_raw,m);
        obs.mag[0]=m[0]; obs.mag[1]=-m[1]; obs.mag[2]=-m[2];
        obs.mag_valid=obs.mag_valid && (cal.stored.flags&SENSOR_CAL_MAG)!=0u;
    }
#if ENABLE_USART6
    const struct stage_setup *set=&flight.setup;
    const enum mtf02_protocol protocol=g_mtf02_diag.active_protocol;
    if (protocol==MTF02_MSP) {
        struct mtf02_msp_sample r;
        if (mtf02_read_msp(&r)) {
            obs.range_ms=r.range_ms; obs.slant_m=r.distance_mm*.001f;
            obs.range_valid=mtf02_msp_range_valid(&r,now);
        }
    } else if (protocol==MTF02_MICOLINK) {
        struct micolink_sample r;
        if (mtf02_read(&r)) {
            obs.range_ms=r.received_ms; obs.slant_m=r.distance_mm*.001f;
            obs.range_valid=micolink_range_valid(&r,now);
        }
    }
    flow->scale=set->flow_verified?set->flow_micro*.000001f:0;
    flow->axis_map=set->flow_axis; flow->integrated=set->flow_protocol==2;
    flow->offset_forward=set->offset_mm[0]*.001f;
    flow->offset_right=set->offset_mm[1]*.001f;
    flow->offset_down=set->offset_mm[2]*.001f;
    flow->ground=set->ground*.001f;
#else
    (void)now; (void)flow;
#endif
    return obs;
}

static struct stage_perf stage_work;
static void add_stage_work(struct stage_cost *cost,uint32_t start,bool fresh)
{
    const uint32_t elapsed=microtime_cycles()-start;
    ++cost->calls;
    cost->fresh+=fresh;
    cost->cycles+=elapsed;
    if(elapsed>cost->peak) cost->peak=elapsed;
}

static struct mtf02_flow_frame nav_last;

static void estimate_frame(const struct stage_flow_config *cfg,struct stage_observation obs,
                           bool use_frame_range,unsigned fault)
{
    struct stage_input *in=&flight.input;
    const struct mtf02_flow_frame *r=&nav_last;
    if(use_frame_range) {
        obs.range_ms=r->range_ms; obs.slant_m=r->range_mm*.001f; obs.range_valid=r->range_ok;
    }
    const unsigned expected=flight.setup.flow_protocol;
    const bool matches=r->protocol==1 ? expected==1 : r->protocol==2 && (expected==2 || expected==3);
    if(fault==MTF_NAV_UART || fault==MTF_NAV_CRC)
        obs.flow_transport=STAGE_FLOW_TRANSPORT_GAP;
    else if(!fault && !r->protocol)
        obs.flow_transport=STAGE_FLOW_TRANSPORT_EMPTY;
    else
        obs.flow_transport=STAGE_FLOW_TRANSPORT_NORMAL;
    obs.flow_valid=r->flow_ok && matches && !fault;
    obs.flow_ms=r->flow_ms; obs.flow_sequence=r->sequence; obs.have_flow_sequence=r->protocol!=0;
    obs.flow_quality=r->quality; obs.flow_time_uncertain=r->timing_uncertain;
    obs.raw_x=(float)r->x; obs.raw_y=(float)r->y;
    const bool had_xy=in->xy_ok;
    const uint32_t prior=flight.estimator.flow_base_ms, dt=in->imu_ms-flight.estimator.imu_ms;
    const float window=flight.estimator.motion_time +
        (flight.estimator.started && dt<=PID_POWER_IMU_MAX_AGE_MS ? dt*.001f : 0.f);
    /* Vibration (main loop owns it; the estimator only reads it). */
    {
        OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL();
        for(unsigned i=0;i<3u;i++) flight.estimator.fusion.vib[i]=imu_extra.vib[i];
        OS_EXIT_CRITICAL();
        flight.estimator.fusion.clip=run_clip();
    }
    last_obs=obs;
    stage_estimate(&flight.estimator,cfg,&obs,in);
    stage_diag_capture(&obs,in,had_xy,prior,window,flight.estimator.flow_ms,
                       flight.estimator.flow_decision,fault);
}

static bool sample_stage(uint32_t now)
{
    struct stage_input *in=&flight.input;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const struct pid_imu imu=pid_imu;
    const struct rc_snapshot rc=g_rc;
    OS_EXIT_CRITICAL();
    const bool previous_sample=flight.seen_imu && in->imu_ms==imu.tick;
    in->imu_ok=imu.valid && now-imu.tick<=PID_POWER_IMU_MAX_AGE_MS;
    stage_radio_frame(&flight,rc.channels,rc_fresh(now,rc.last_tick,rc.valid),
        rc_is_failsafe(&rc),rc.last_tick,now);
    flight.mag_fresh=(g_sensor.valid_mask&SENSOR_MAG) && now-g_sensor.good_tick[1]<150u;
    if (!in->imu_ok) {
        if (in->xy_ok) stage_diag_imu_loss(now);
        in->height_ok=false; in->xy_ok=false; in->baro_aided=false; return false;
    }
    if (previous_sample) return false;
    flight.seen_imu=true; in->imu_ms=imu.tick;
    if(diag_imu.have) {
        const uint32_t gap=imu.cycles-consumed_sample_cycles;
        if(gap>diag_imu.gap_max_cycles) diag_imu.gap_max_cycles=gap;
    }
    diag_imu.have=true; ++diag_imu.samples;
    consumed_sample_cycles=imu.cycles;
    const float w=imu.q[0],x=imu.q[1],y=imu.q[2],z=imu.q[3];
    /* Level trim: the frame is level when the IMU reads the stored offset. */
    const float trim_rad=.01f*.01745329252f;
    in->angle[0]=stage_atan2(2*(w*x+y*z),1-2*(x*x+y*y))-flight.setup.trim_cdeg[0]*trim_rad;
    in->angle[1]=-stage_asin(2*(w*y-z*x))-flight.setup.trim_cdeg[1]*trim_rad;
    in->angle[2]=-stage_atan2(2*(w*z+x*y),1-2*(y*y+z*z));
    for(unsigned i=0;i<3;i++) in->rate[i]=imu.radians[i];
    struct stage_flow_config flow={0};
    const struct stage_observation obs=stage_observation(now,&flow);
    mtf02_nav_capture(true);
    unsigned fault=0, consumed=0;
    struct mtf02_flow_frame frame;
    /* A full FIFO cannot exceed its configured depth. Never process a frame
     * that arrived after this IMU tick. Raw range-only messages remain usable
     * even when the flow channel is silent. */
    while(mtf02_nav_frame(in->imu_ms,&frame,&fault)) {
        const bool had_xy=in->xy_ok, had_height=in->height_ok;
        nav_last=frame; ++consumed;
        estimate_frame(&flow,obs,true,0);
        if((had_xy && !in->xy_ok) || (had_height && !in->height_ok)) break;
    }
    if(fault) nav_last=(struct mtf02_flow_frame){0};
    if(fault || !consumed) estimate_frame(&flow,obs,false,fault);
    return true;
}

static bool measured_stage_sample(uint32_t now)
{
    const uint32_t start=microtime_cycles();
    const bool fresh=sample_stage(now);
    add_stage_work(&stage_work.sampling,start,fresh);
    return fresh;
}

/* Read-only debugger snapshot of the last failed physical capture. */
volatile struct stage_cal_gap_diag {
    uint32_t at_ms, reason_detail, transport_fault, pairs, prior_ms, current_ms;
    uint32_t prior_seq, current_seq, batch_count, batch_index, quality, sensor_ms;
} g_stage_cal_gap;

static void cal_gap_snapshot(const struct stage_flow_cal *cal,uint32_t now,unsigned fault,
                            uint32_t previous_ms,uint32_t previous_seq,
                            const struct mtf02_flow_frame *frame)
{
    g_stage_cal_gap=(struct stage_cal_gap_diag){now,cal->gap_detail,fault,cal->pairs,
        previous_ms,frame->flow_ms,previous_seq,frame->sequence,frame->batch_count,
        frame->batch_index,frame->quality,frame->sensor_ms};
}

static void service_flow_cal(bool busy)
{
    static bool capturing, have_frame;
    static struct mtf02_flow_frame latest;
    struct stage_flow_cal *cal=&flight.cal;
    if(cal->state!=CAL_RUNNING) {
        if(capturing) mtf02_cal_capture(0);
        capturing=have_frame=false;
        return;
    }
    if(!capturing) {
        mtf02_cal_capture(cal->protocol);
        capturing=true; have_frame=false;
    }
    if(busy || !flight.input.imu_ok) {
        stage_cal_abort(cal,busy?CAL_POWER:CAL_IMU); return;
    }
    /* The USART6 task queues every decoded vector even when multiple frames
     * arrive in one DMA drain. A missing frame invalidates the whole leg. */
    unsigned fault=0;
    struct mtf02_flow_frame frame;
    do {
        const bool fresh=mtf02_cal_frame(&frame,&fault);
        const uint32_t stamp=OSTimeGet();
        if(fault) {
            cal_gap_snapshot(cal,stamp,fault,cal->last_flow_ms,cal->last_flow_sequence,&latest);
            if(cal->rotation) { stage_cal_rot_gap(cal); continue; }
            stage_cal_abort(cal,CAL_GAP);
            break;
        }
        if(fresh) { latest=frame; have_frame=true; }
        if(!have_frame) {
            if(cal->rotation) {
                const uint32_t rot_timeout=cal->timeout_ms?cal->timeout_ms:CAL_ROT_TIMEOUT_MS;
                if(stamp-cal->start_ms>rot_timeout) stage_cal_abort(cal,CAL_TIMEOUT);
                else cal->reason=CAL_FLOW;
                break;
            }
            if(stamp-cal->start_ms>100u) {
                stage_cal_abort(cal,CAL_GAP); cal->gap_detail=2;
                const struct mtf02_flow_frame empty={0};
                cal_gap_snapshot(cal,stamp,0,0,0,&empty);
            }
            break;
        }
        const float raw_slant=latest.range_mm*.001f;
        const float comp_slant=raw_slant+.001f*(float)stage_param(PARAM_FLOW_RANGE_OFFSET);
        struct stage_cal_sample sample={.now_ms=stamp,.imu_ms=flight.input.imu_ms,
            .range_ms=latest.range_ms,.flow_ms=latest.flow_ms,.flow_sequence=latest.sequence,
            .protocol=latest.protocol,.quality=latest.quality,.imu_ok=flight.input.imu_ok,
            .batch_count=latest.batch_count,.batch_index=latest.batch_index,
            .have_sensor_clock=latest.have_sensor_clock,.sensor_ms=latest.sensor_ms,.sensor_sequence=latest.sensor_sequence,
            .range_ok=latest.range_ok,.flow_ok=latest.flow_ok,.roll=flight.input.angle[0],
            .pitch=flight.input.angle[1],.slant_m=comp_slant>.04f?comp_slant:raw_slant,
            .x=(float)latest.x,.y=(float)latest.y};
        for(unsigned i=0;i<3;i++) sample.rate[i]=flight.input.rate[i];
        const uint32_t previous_ms=cal->last_flow_ms, previous_seq=cal->last_flow_sequence;
        stage_cal_sample(cal,&sample);
        if(cal->state==CAL_INVALID && cal->reason==CAL_GAP)
            cal_gap_snapshot(cal,stamp,0,previous_ms,previous_seq,&latest);
        if(!fresh) break;
    } while(cal->state==CAL_RUNNING);
}

/* ---- Calibration and flight-recorder services of the motor task ---- */

static struct cal_still_params cal_params(bool mag)
{
    return (struct cal_still_params){.still_ms=(uint32_t)stage_param(PARAM_CAL_STILL_MS),
        .rate_max=.001f*(float)stage_param(PARAM_CAL_STILL_RATE),
        .accel_std_max=.001f*(float)stage_param(PARAM_CAL_STILL_ACCEL),
        .residual_max=.001f*(float)stage_param(mag?PARAM_MCAL_RESIDUAL:PARAM_ACAL_RESIDUAL),
        .span_min=.001f*(float)stage_param(PARAM_MCAL_SPAN)};
}

/* Feeds the calibration sessions with fresh samples; a run, the bench or
 * motor output cancels them (the reply then shows state 0). */
static void service_calibration(uint32_t now,bool locked)
{
    static uint32_t imu_seen, mag_seen;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const struct imu_extra x=imu_extra;
    const struct pid_imu imu=pid_imu;
    const int16_t mag[3]={g_sensor.data.mag_x,g_sensor.data.mag_y,g_sensor.data.mag_z};
    const uint32_t mag_tick=g_sensor.good_tick[1];
    const bool mag_valid=(g_sensor.valid_mask&SENSOR_MAG)!=0;
    OS_EXIT_CRITICAL();
    cal.accel_ok=imu.valid && now-x.tick<=PID_POWER_IMU_MAX_AGE_MS;
    cal.mag_ok=mag_valid && now-mag_tick<150u;
    if(locked) {
        if(cal.accel.state) accel_cal_cancel(&cal.accel);
        if(cal.mag.state) mag_cal_cancel(&cal.mag);
    }
    if(cal.accel.state && cal.accel_ok && x.tick!=imu_seen) {
        const struct cal_still_params p=cal_params(false);
        float g[3];
        for(unsigned i=0;i<3u;i++) g[i]=x.accel[i]*(1.f/MPU6050_ACCEL_LSB_PER_G);
        accel_cal_sample(&cal.accel,g,imu.radians,imu_seen?x.tick-imu_seen:IMU_PERIOD_MS,&p);
    }
    imu_seen=x.tick;
    /* 20 samples a second are plenty for a hand turn and bound the cost of
     * re-spreading a full sample set (about 2000 distances) in this task. */
    static uint32_t mag_due;
    if(cal.mag.state!=CAL_STATE_IDLE && cal.mag_ok && mag_tick!=mag_seen && (int32_t)(now-mag_due)>=0) {
        mag_due=now+50u;
        mag_cal_sample(&cal.mag,mag);
    }
    mag_seen=mag_tick;
}

/* ACAL, MCAL and FREC (stage_link.h, ctx->infra). */
static unsigned infra_request(const struct stage_request *r,bool locked,int32_t *v,unsigned *n,int *failure)
{
    if(r->op==ST_ACAL || r->op==ST_MCAL) {
        const bool mag=r->op==ST_MCAL;
        const struct cal_still_params p=cal_params(mag);
        const unsigned status=sensor_cal_request(&cal,mag,r->n,r->arg,locked,&p,v,n,failure);
        if(cal.changed) {
            publish_calibration();
            /* Keep the same frame level under the new accelerometer
             * calibration (TRIM may still be captured again). */
            int16_t trim[2]={flight.setup.trim_cdeg[0],flight.setup.trim_cdeg[1]};
            if(!mag && sensor_cal_retrim(&cal.before,&cal.stored,trim,STAGE_TRIM_MAX_CDEG)) {
                flight.setup.trim_cdeg[0]=trim[0]; flight.setup.trim_cdeg[1]=trim[1];
            }
        }
        return status;
    }
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
    if(r->op==ST_FREC) {
        if(r->n==1 && r->arg[0]==0) { flight_rec_summary(v); *n=STAGE_FREC_SUMMARY; return 0; }
        if(r->n==1 && r->arg[0]>=1 && r->arg[0]<=STAGE_FREC_LIST) {
            for(unsigned i=0;i<STAGE_FREC_VALUES;i++) v[i]=0;
            v[0]=r->arg[0];
            if(!flight_rec_info((unsigned)r->arg[0],v)) v[1]=0;
            *n=STAGE_FREC_VALUES; return 0;
        }
        /* Cancel the export in progress (3, 0): reply 3, 1 when one was cancelled. */
        if(r->n==2 && r->arg[0]==3 && r->arg[1]==0) {
            v[0]=3; v[1]=flight_rec_export_cancel()?1:0; *n=2; return 0;
        }
        /* Export-confirm (1) and discard (2): only the exported mark is programmed. */
        if(r->n==2 && (r->arg[0]==1 || r->arg[0]==2) && r->arg[1]>0) {
            if(!flight_rec_mark((uint32_t)r->arg[1],r->arg[0]==2)) { *failure=STAGE_BAD_CONFIG; return 2; }
            v[0]=r->arg[0]; v[1]=r->arg[1]; *n=2; return 0;
        }
    }
#else
    (void)locked; (void)failure;
#endif
    return 1;
}

/* Run edges: reset vibration clip baseline on each run. Learned hover thrust
 * is adopted explicitly via PAR 131 and written to Flash when idle. */
static void track_run(void)
{
    static bool was_active;
    const struct stage_controller *c=&flight.control;
    if(c->active && !was_active) run_clip_base=imu_extra.clip;
    was_active=c->active;
}

/* USART1 (HC-05) rate: the module decides it (set once with hc05_setup), the
 * board follows. It starts at the rate that worked last time (parameter 92,
 * written only by the board, read-only for the station), and while it hears
 * no valid frame it alternates every 3 s between 115200 and 9600 (a new or
 * factory-reset module is at 9600). The first valid frame latches the rate
 * until reboot and records it in parameter 92 for display. */
static void service_link_baud(uint32_t now,bool idle,bool heard)
{
    static uint32_t baud=BLUETOOTH_BAUD, switched_ms;
    static bool started, latched;
    if(heard && !latched) {
        latched=true; /* the HC-05 rate only changes with a power cycle */
        if(stage_param(PARAM_LINK_BAUD)!=(int32_t)(baud/100u)) (void)stage_param_set(PARAM_LINK_BAUD,(int32_t)(baud/100u));
    }
    if(!settings_ready() || !idle || latched) return;
    uint32_t next=baud;
    if(!started) { next=(uint32_t)stage_param(PARAM_LINK_BAUD)==1152u?115200u:BLUETOOTH_BAUD; started=true; switched_ms=now; }
    else if(now-switched_ms>3000u) next=baud==115200u?BLUETOOTH_BAUD:115200u;
    if(next==baud) return;
    baud=next; switched_ms=now; ui_baud=baud;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    USART1_Init(baud);
    OS_EXIT_CRITICAL();
}

/* HC-05 rate setup (the module's EN pin is not wired to the MCU). Hold the
 * HC-05 key while the board powers up: the module starts in AT mode at a
 * fixed 38400 baud. In the first seconds after boot the board asks "AT" at
 * 38400; an "OK" means AT mode, and the board sets the module to 115200 and
 * stores parameter 92 = 1152 (the station shows it). No answer (normal
 * start): nothing happens and the link starts at the stored rate. Returns
 * true while it owns USART1 (the command reader must not consume its bytes). */
static volatile bool g_hc05_setup = true; /* the Bluetooth task stays silent while true */
static bool hc05_setup(uint32_t now,uint32_t boot)
{
    enum { WAIT, ASK, SET, DONE };
    static uint8_t state=WAIT, tries;
    static uint32_t since;
    static char seen[24];
    static uint8_t seen_n;
    if(state==DONE) { g_hc05_setup=false; return false; }
    if(state==WAIT) {
        /* The module needs about 0.8 s after power-up before it answers. */
        if(now-boot<900u || !settings_ready()) return true;
        USART1_Init(38400u); serial_discard_rx(1);
        (void)serial_write(1,"AT\r\n",4); since=now; seen_n=0; state=ASK; tries=1;
        return true;
    }
    uint8_t byte;
    while(serial_read(1,&byte)) {
        if(seen_n<sizeof seen-1u) seen[seen_n++]=(char)byte;
        seen[seen_n]=0;
    }
    bool ok=false;
    for(unsigned i=0;i+1u<seen_n;i++) if(seen[i]=='O' && seen[i+1]=='K') ok=true;
    if(state==ASK) {
        if(ok) {
            serial_discard_rx(1); seen_n=0;
            static const char cmd[]="AT+UART=115200,0,0\r\n";
            (void)serial_write(1,cmd,sizeof cmd-1u); since=now; state=SET;
            return true;
        }
        if(now-since<=350u) return true;
        if(tries<2u) { serial_discard_rx(1); seen_n=0; (void)serial_write(1,"AT\r\n",4); since=now; ++tries; return true; }
    } else if(!ok && now-since<=800u) return true;
    /* Done, refused or an ordinary start: back to the stored rate;
     * keep_settings stores parameter 92 by itself (it follows the CRC). */
    if(state==SET && ok) (void)stage_param_set(PARAM_LINK_BAUD,1152);
    ui_baud = (uint32_t)stage_param(PARAM_LINK_BAUD) * 100u;
    USART1_Init(ui_baud);
    serial_discard_rx(1); state=DONE;
    return false;
}

/* Stage index for OLED status display (4 manual, 5 height, 6 hold/yaw, 7 move). */
static uint8_t ui_step(enum stage_mode target)
{
    switch (target) {
    case STAGE_MANUAL: return 4u;
    case STAGE_HEIGHT: return 5u;
    case STAGE_HOLD: case STAGE_YAW: return 6u;
    case STAGE_MOVE: case STAGE_BRAKE: return 7u;
    default: return 0u;
    }
}

/* Pure software MCU reset (keeps all stored settings; platform_guard.c
 * classifies SYSRESETREQ without fault_new as PLATFORM_RESET_SOFTWARE). */
static void soft_reboot(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    (void)cpu_sr;
    motor_output_stop();
    __asm volatile ("dsb" ::: "memory");
    MMIO32(0xe000ed0cu) = 0x05fa0004u | (MMIO32(0xe000ed0cu) & 0x700u);
    __asm volatile ("dsb" ::: "memory");
    for (;;) { }
}

/* On-board K2 quick level trim using the exact same criteria as ST_TRIM:
 * valid fresh IMU, all 3 body rates < 3 deg/s, resulting roll/pitch within +-10 deg. */
static uint8_t board_level_trim(uint32_t now)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const struct pid_imu imu = pid_imu;
    OS_EXIT_CRITICAL();
    if (!imu.valid || now - imu.tick > PID_POWER_IMU_MAX_AGE_MS) return UI_RES_TRIM_IMU;
    for (unsigned i = 0; i < 3u; ++i)
        if (imu.radians[i] < -.05236f || imu.radians[i] > .05236f) return UI_RES_TRIM_MOVE;
    const float w = imu.q[0], x = imu.q[1], y = imu.q[2], z = imu.q[3];
    const float deg[2] = {
        stage_atan2(2.f * (w * x + y * z), 1.f - 2.f * (x * x + y * y)) * 5729.5779513f,
        -stage_asin(2.f * (w * y - z * x)) * 5729.5779513f
    };
    int32_t raw[2];
    for (unsigned i = 0; i < 2u; ++i) {
        if (!(deg[i] > -1e5f && deg[i] < 1e5f)) return UI_RES_TRIM_IMU;
        raw[i] = (int32_t)(deg[i] + (deg[i] < 0.f ? -.5f : .5f));
        if (raw[i] < -STAGE_TRIM_MAX_CDEG || raw[i] > STAGE_TRIM_MAX_CDEG) return UI_RES_TRIM_TILT;
    }
    flight.setup.trim_cdeg[0] = (int16_t)raw[0];
    flight.setup.trim_cdeg[1] = (int16_t)raw[1];
    return UI_RES_TRIM_OK;
}

static void raw_rc_switches(const struct rc_snapshot *rc, bool rx_raw, bool *swd_high, uint8_t *swa)
{
    *swd_high = false;
    *swa = 3u;
    if (!rx_raw) return;
    const unsigned ch_swd = flight.setup.channel[4];
    if (ch_swd >= 1u && ch_swd <= 8u) {
        const uint16_t us = rc->channels[ch_swd - 1u];
        if (us >= 800u && us <= 2200u)
            *swd_high = (flight.setup.reverse & 16u) ? us < 1250u : us > 1750u;
    }
    const unsigned ch_swa = (unsigned)stage_param(PARAM_MODE_SWITCH_CH);
    if (ch_swa >= 1u && ch_swa <= 8u) {
        uint16_t us = rc->channels[ch_swa - 1u];
        if (us >= 800u && us <= 2200u) {
            if (stage_param(PARAM_MODE_SWITCH_REVERSE)) us = (uint16_t)(3000u - us);
            *swa = us < 1300u ? 0u : us > 1700u ? 2u : 1u;
        }
    }
}

/* Motor task, every loop: latched warning, all 8 WS2812 LEDs; 10 Hz (and on
 * every event/state/prompt change) the screen view. Display only. */
static void publish_ui(uint32_t now, const struct esc_power_sample *power, uint32_t power_tick,
                       uint16_t events, bool motors, bool sampling, bool idle_now,
                       bool rx_ok, bool rx_held, bool swd_high, uint8_t raw_swa, bool bt_ok)
{
    static uint8_t warning, cleared, prev_lo_state;
    static struct ui_prompt_snap prev_prompt;
    static struct ui_finder finder;
    static bool crashed, was_active, prev_saving;
    const struct stage_controller *c = &flight.control;
    const bool lo_changed = flight.liftoff.state != prev_lo_state;
    if ((c->active && !was_active) || lo_changed) {
        if (c->active && !was_active) crashed = false;
        prev_lo_state = flight.liftoff.state;
        screen_activity(); /* a run or Lift off state change wakes the screen */
    }
    was_active = c->active;
    warning = ui_warning_latch(warning, events);
    if (events & STAGE_EV_CRASH) crashed = true;
    if (ui_clear_count != cleared) {
        cleared = ui_clear_count;
        warning = UI_WARN_NONE;
        crashed = false;
        /* Field self-recovery without PC: in Lift off mode, USER 2 s hold while
         * idle with SWD lowered acknowledges an abnormal reset lock (e.g. BOR
         * glitch on battery plug-in); still strictly blocked until confirmed. */
        if (stage_param(PARAM_LIFTOFF_MODE) != 0 && idle_now && !swd_high && !platform_live_allowed()) {
            (void)platform_acknowledge();
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
            if (stage_param(PARAM_LIFTOFF_BEEP)) (void)board_bench_tone(80u);
#endif
        }
    }
    const bool stepped = c->active && (c->degrade == STAGE_DEG_STEPPED ||
                         (c->mode == STAGE_MANUAL && !c->knob_thrust && !c->loss_ramp));
    const bool landing = c->land_request || c->descend;
    const struct ui_finder_input fin = {
        .enabled = stage_param(PARAM_LIFTOFF_MODE) != 0 && stage_param(PARAM_LIFTOFF_BEEP) != 0,
        .active = c->active, .idle = idle_now,
        .crashed = crashed || flight.liftoff.crashed,
        .rc_loss = c->active && c->rc_loss,
        .rc_ok = rx_ok, .swd_high = swd_high,
        .user_pressed = (board_keys & UI_KEY_USER) != 0u
    };
    const uint16_t finder_tone = ui_finder_update(&finder, &fin, now);
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
    if (finder_tone) (void)board_bench_tone(finder_tone);
    const struct ui_light_input light = {.active = c->active, .motors = motors, .rc_loss = c->rc_loss,
        .stepped = stepped, .landing = landing, .crashed = crashed, .mode = (uint8_t)c->mode,
        .battery_low = c->active && flight.battery.warned};
    board_bench_motor_light((uint8_t)ui_light_select(&light));
    const enum ui_lamp rgb1 = ui_link_rx_lamp(rx_ok, rx_held, c->active && c->rc_loss);
    const enum ui_lamp rgb6 = ui_link_bt_lamp(bt_ok, ui_baud);
    board_bench_link_lights((uint8_t)rgb1, (uint8_t)rgb6);
    const bool lo_led = stage_param(PARAM_LIFTOFF_MODE) != 0 && stage_param(PARAM_LIFTOFF_STATUS_LED) != 0;
    const enum ui_lamp rgb7 = lo_led ? ui_liftoff_craft_lamp(true, flight.liftoff.state, flight.liftoff.craft_block,
        c->active && flight.battery.warned, c->active ? c->degrade : 0u) : UI_LAMP_OFF;
    const enum ui_lamp rgb8 = lo_led ? ui_liftoff_swd_lamp(true, flight.liftoff.state, flight.liftoff.swd_block)
        : UI_LAMP_OFF;
    board_bench_status_lights((uint8_t)rgb7, (uint8_t)rgb8);
#else
    (void)motors; (void)stepped; (void)finder_tone;
#endif
#if defined(ENABLE_OLED) && ENABLE_OLED
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const struct ui_prompt_snap pr = ui_prompt_shared;
    const bool imu_now = pid_imu.valid && (uint32_t)(now - pid_imu.tick) <= PID_POWER_IMU_MAX_AGE_MS;
    const uint32_t sens_valid = g_sensor.valid_mask;
    const uint32_t baro_tick = g_sensor.good_tick[2], mag_tick = g_sensor.good_tick[1];
    OS_EXIT_CRITICAL();
    const bool pr_changed = pr.prompt != prev_prompt.prompt || pr.result != prev_prompt.result ||
                            pr.sec != prev_prompt.sec || pr.holding != prev_prompt.holding;
    prev_prompt = pr;
    const bool saving_now = idle_now && settings_busy();
    const bool save_changed = saving_now != prev_saving;
    prev_saving = saving_now;
    static uint32_t next_ms;
    if (!events && !lo_changed && !pr_changed && !save_changed && (int32_t)(now - next_ms) < 0) return;
    next_ms = now + 100u;
    struct oled_view v = {0};
    v.live = c->active; v.preview = c->active && c->preview;
    v.liftoff = stage_param(PARAM_LIFTOFF_MODE) != 0;
    v.saving = saving_now;
    v.step = ui_step(flight.target);
    v.mode = c->active ? (uint8_t)c->mode : 0u;
    v.swa = sampling ? (flight.has_switch ? (flight.level < 3u ? flight.level : 3u) : 3u) : raw_swa;
    v.degrade = c->active ? c->degrade : 0u;
    v.run = !c->active ? OLED_RUN_ENDED : c->rc_loss ? OLED_RUN_RC_LOSS :
            c->land_request && flight.land_cause == 13 ? OLED_RUN_BATTERY :
            landing || c->mode == STAGE_LAND ? OLED_RUN_LANDING :
            c->takeoff ? OLED_RUN_TAKEOFF : c->on_ground ? OLED_RUN_GROUND : OLED_RUN_FLYING;
    v.warning = warning;
    v.lo_state = flight.liftoff.state;
    v.lo_craft_block = flight.liftoff.craft_block;
    v.lo_swd_block = flight.liftoff.swd_block;
    const uint8_t swa_lvl = sampling ? (flight.takeover_high ? 0u : (flight.has_switch ? flight.level : 2u))
                                     : (raw_swa < 3u ? raw_swa : 2u);
    v.lo_swa_mode = (uint8_t)stage_liftoff_swa_mode(swa_lvl);
    v.lo_ceiling_dm = (uint16_t)((stage_param(PARAM_HEIGHT_CEILING) + 50) / 100);
    v.height_ok = flight.input.height_ok;
    const float height_cm = flight.input.height * 100.f;
    v.height_cm = (int16_t)(height_cm > 32767.f ? 32767 : height_cm < -32767.f ? -32767 : (int)height_cm);
    v.pack_ok = now - power_tick <= MOTOR_POWER_RUN_AGE_MS && (power->flags & ESC_VIN_VALID);
    v.pack_mv = (uint16_t)(power->vin_prot_mv > 65535u ? 65535u : power->vin_prot_mv);
    v.percent_ok = v.pack_ok && g_battery_cells == 3u && esc_battery_3s_percent(power, &v.percent);
    v.cells = g_battery_cells;
    v.current_ok = v.pack_ok && (power->flags & ESC_CURRENT_CALIBRATED) != 0u;
    v.current_ma = (uint16_t)(power->current_ma > 65535u ? 65535u : power->current_ma);
    const int32_t wmv = stage_param(PARAM_BATTERY_WARN_CELL), lmv = stage_param(PARAM_BATTERY_LAND_CELL);
    v.warn_cell_dv = wmv > 0 ? (uint8_t)((wmv + 50) / 100) : 0u;
    v.land_cell_dv = lmv > 0 ? (uint8_t)((lmv + 50) / 100) : 0u;
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
    if (rec.on) {
        const uint32_t planned = (uint32_t)stage_param(PARAM_REC_MINUTES), used = (now - rec.start_ms) / 60000u;
        v.rec = OLED_REC_ON; v.rec_minutes = (uint8_t)(used < planned ? planned - used : 0u);
    } else {
        uint32_t sequence, bytes;
        v.rec = flight_rec_space(&sequence, &bytes) ? OLED_REC_READY : sequence ? OLED_REC_EXPORT : OLED_REC_NONE;
    }
#endif
    v.imu_hz = ui_imu_hz; v.baud = ui_baud;
    v.imu_ok = imu_now;
    v.rx_ok = rx_ok; v.rx_held = rx_held; v.swd_high = swd_high; v.bt_ok = bt_ok;
    const struct stage_fusion *f = &flight.estimator.fusion;
    v.health = sampling ? f->health : 0u;
    if (sampling) {
        v.mag_ok = f->mag_ok;
        v.range_ok = last_obs.range_valid;
        v.range_mm = (uint16_t)(last_obs.slant_m > 0.f && last_obs.slant_m < 65.f ? last_obs.slant_m * 1000.f + .5f : 0.f);
        v.baro_ok = last_obs.baro_valid;
        v.flow_ok = last_obs.flow_valid; v.flow_quality = last_obs.flow_quality;
    } else {
        v.baro_ok = (sens_valid & SENSOR_BARO) != 0u && (uint32_t)(now - baro_tick) <= 500u;
        v.mag_ok = (sens_valid & SENSOR_MAG) != 0u && (uint32_t)(now - mag_tick) < 150u;
#if ENABLE_USART6
        if (g_mtf02_diag.active_protocol == MTF02_MSP) {
            struct mtf02_msp_sample r;
            if (mtf02_read_msp(&r)) {
                v.range_ok = mtf02_msp_range_valid(&r, now);
                v.range_mm = (uint16_t)(r.distance_mm > 0 && r.distance_mm < 65535 ? r.distance_mm : 0);
                v.flow_ok = mtf02_msp_flow_valid(&r, now);
                v.flow_quality = r.flow_quality;
            }
        } else if (g_mtf02_diag.active_protocol == MTF02_MICOLINK) {
            struct micolink_sample r;
            if (mtf02_read(&r)) {
                v.range_ok = micolink_range_valid(&r, now);
                v.range_mm = (uint16_t)(r.distance_mm < 65535u ? r.distance_mm : 0u);
                v.flow_ok = micolink_flow_valid(&r, now);
                v.flow_quality = r.flow_quality;
            }
        }
#endif
    }
    v.cal_flags = cal.stored.flags;
    v.accel_residual = cal.stored.accel_residual; v.mag_residual = cal.stored.mag_residual;
    v.accel_state = cal.accel.state; v.accel_faces = cal.accel.faces;
    v.mag_state = cal.mag.state; v.mag_covered = cal.mag.covered;
    v.store_sequence = flight.store.sequence;
    v.trim_cdeg[0] = flight.setup.trim_cdeg[0]; v.trim_cdeg[1] = flight.setup.trim_cdeg[1];
    v.prompt = pr.prompt; v.prompt_result = pr.result;
    v.prompt_sec = pr.sec; v.prompt_holding = pr.holding;
    OS_ENTER_CRITICAL();
    ui_view = v;
    OS_EXIT_CRITICAL();
    if (pr_changed) (void)OSSemPost(oled_event);
#else
    (void)now; (void)power; (void)power_tick; (void)landing; (void)sampling;
    (void)rx_ok; (void)rx_held; (void)swd_high; (void)raw_swa; (void)bt_ok;
#endif
}

static void motor_task(void *arg)
{
    const uint32_t boot = OSTimeGet();
    struct remote_bench bench = {.token_source = microtime_cycles() | 1u};
    struct remote_parser parser = {0};
    uint32_t rx_faults = 0;
    uint32_t quiet_since = 0;
    bool probe_stream = false;
    unsigned pending_reply=0;
    uint32_t profile_since=boot;
    stage_link_init(&flight);
    (void)arg;
    for (;;) {
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const struct esc_power_sample power=g_esc_power;
        const uint32_t power_tick=g_esc_power_tick,power_count=g_esc_power_samples;
        const uint32_t now=OSTimeGet();
        OS_EXIT_CRITICAL();
        if (now - quiet_since >= REMOTE_LEASE_MS) probe_stream = false;
        if (pending_reply && serial_write_control(flight_reply,pending_reply)) pending_reply=0;
        /* The bench CH8 band follows SWD's reverse bit (stage setup bit 4). */
        const bool ch8_allowed = remote_bench_check_ch8(&bench, ch8_stop_enabled,
            rc_fresh(now, g_rc.last_tick, g_rc.valid), g_rc.channels[7], (flight.setup.reverse & 16u) != 0u);
        const bool powered=pid_trial_power_active() || (flight.control.active && !flight.control.preview) || flight.test_motor;
        const enum remote_stop_reason supply=supply_reason(now,&power,power_tick,power_count,powered);
        const enum remote_stop_reason guard_reason=motor_guard_reason(now,boot,supply);
        const bool allowed=ch8_allowed && guard_reason==REMOTE_SAFE;
        if (bench.armed && guard_reason!=REMOTE_SAFE) remote_bench_stop(&bench,guard_reason);
        /* An absent receiver is handled by the flight controller. A real low
         * on the enabled kill channel has unconditional priority. */
        keep_settings(now,!flight.control.active && flight.cal.state!=CAL_RUNNING && !pid_trial_busy() &&
                      !bench.token && !bench.armed && !motor_output_active_mask() &&
                      cal.accel.state!=CAL_STATE_RUNNING && cal.mag.state!=CAL_STATE_RUNNING);
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
        flight_rec_plan((unsigned)stage_param(PARAM_REC_MINUTES));
#endif
        service_calibration(now,flight.control.active || pid_trial_busy() || bench.token || bench.armed ||
                            motor_output_active_mask() || flight.test_motor);
        bool heard=false; /* a valid request or frame arrived (link rate hunt) */
        /* A PLL failure leaves the core on HSI 16 MHz with every divider
         * computed for 84 MHz (motor timers, SysTick, links): no motor output. */
        const bool stage_power_ok = now-boot>=MOTOR_ARM_MS && settings_ready() && g_battery_cells==3u &&
            !motor_output_fault() && supply==REMOTE_SAFE && g_board_clock.source!=BOARD_CLOCK_HSI_ONLY &&
            platform_live_allowed(); /* a watchdog, fault or brown-out reset is confirmed first */
        if(now-profile_since>=1000u) {
            stage_work.span_ms=now-profile_since;
            flight.perf=stage_work;
            stage_work=(struct stage_perf){0};
            profile_since=now;
        }
        bool sampling=flight.control.active || flight.cal.state==CAL_RUNNING ||
                      ((stage_param(PARAM_LIFTOFF_MODE)!=0 || (have_stage_query && now-last_stage_query<1500u)) &&
                      !bench.token && !pid_trial_busy());
        if(!sampling) {
            mtf02_nav_capture(false);
            nav_last.protocol=0; nav_last.flow_ok=false;
        }
        bool sample_ready=sampling && measured_stage_sample(now);
        service_flow_cal(flight.control.active || bench.token || pid_trial_busy() || motor_output_active_mask());
        const bool kill_asserted=ch8_stop_enabled && rc_fresh(now,g_rc.last_tick,g_rc.valid) && !ch8_allowed;
        if (flight.control.active && !flight.control.preview && kill_asserted) {
            stage_disarm(&flight,STAGE_ARM_LOW);
            record_stage_transition(now,false);
        }
        const struct serial_stats stats = serial_get_stats(1);
        if (stats.errors + stats.rx_dropped != rx_faults) {
            rx_faults = stats.errors + stats.rx_dropped;
            remote_bench_stop(&bench, REMOTE_IO_FAULT);
            parser.length = 0;
            flight_reader.size=0;
            serial_discard_rx(1);
        }
        remote_bench_poll(&bench, now, allowed);
        uint8_t byte;
        const bool hc05_owns=hc05_setup(now,boot);
        for (unsigned count = 0; !hc05_owns && count < 24u && serial_read(1, &byte); ++count) {
            /* A binary sync interrupts a truncated ASCII request so STOP
             * remains available. Never interpret ASCII inside binary payload. */
            if (parser.length && now-parser.last_byte_ms>=REMOTE_INTERBYTE_MS) parser.length=0;
            if (byte==0xa5 && !parser.length) flight_reader.size=0;
            if (!parser.length && (flight_reader.size || byte=='@')) {
                struct stage_request req;
                if (stage_read(&flight_reader,byte,now,&req)) {
                    heard=true;
                    /* Any stage traffic that leads to a run keeps the estimator
                     * sampling, including the settings read the client does right
                     * before START: otherwise height and flow would go stale during
                     * that read and a preview of the altitude stage and later ones
                     * fails with a bad-height reason. Discovery, PERF, STORE polls,
                     * PING, STOP and the motor check do not wake it. */
                    if(req.op!=ST_CAP && req.op!=ST_PERF && req.op!=ST_STORE && req.op!=ST_PING &&
                       req.op!=ST_STOP && req.op!=ST_MOTOR && req.op!=ST_PERI && req.op!=ST_FREC &&
                       req.op!=ST_ACAL && req.op!=ST_MCAL) {
                        if(!sampling && !bench.token && !pid_trial_busy()) {
                            sample_ready=measured_stage_sample(now);
                            sampling=true;
                        }
                        last_stage_query=now; have_stage_query=true;
                    }
                    struct stage_context context = {.busy=bench.armed || bench.token || pid_trial_busy(),
                        .motor_output=motor_output_active_mask()!=0,
                        .power_ok=stage_power_ok,.kill_active=kill_asserted || flight.radio_held,
                        /* Pre-arm start checks (stage_link.h). */
                        .accel_calibrated=(cal.stored.flags&SENSOR_CAL_ACCEL)!=0u ? 1 : -1,
                        .gyro_bias_ok=pid_imu.valid ? 1 : -1, .have_i2c=true,
                        .i2c_errors=g_i2c.nacks+g_i2c.timeouts+g_i2c.stuck+g_i2c.bus_errors,
                        /* Platform refusals get their own reason instead of a power fault: an
                         * unconfirmed watchdog, fault or brown-out reset (21); the PLL lost, the
                         * core on HSI 16 MHz with every divider set for 84 MHz (22). HSE lost but
                         * the PLL on HSI at 84 MHz is flyable and only shown in the self-check. */
                        .start_block=!platform_live_allowed() ? STAGE_RESET_UNCONFIRMED :
                            g_board_clock.source==BOARD_CLOCK_HSI_ONLY ? STAGE_CLOCK_FAULT : 0u};
                    int32_t peripheral[STAGE_PERI_VALUES];
                    if (req.op==ST_PERI) { peripheral_status(now,peripheral); context.peripheral=peripheral; }
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
                    int32_t record_block[2];
                    const bool ring_override = stage_param(PARAM_LIFTOFF_MODE)!=0 && stage_param(PARAM_LIFTOFF_RING_OVERWRITE)!=0;
                    if (req.op==ST_START && !ring_override) {
                        uint32_t sequence,bytes;
                        if (!flight_rec_space(&sequence,&bytes)) {
                            record_block[0]=(int32_t)sequence; record_block[1]=(int32_t)bytes;
                            context.record_block=record_block;
                        }
                    }
#endif
                    context.infra=infra_request;
                    if (req.op==ST_START || req.op==ST_GAINS)
                        for(unsigned i=0;i<3;i++) context.rate[i]=(struct rate_pid_gains){
                            pid_trial_get_gain(i*3)*.001f,pid_trial_get_gain(i*3+1)*.001f,
                            pid_trial_get_gain(i*3+2)*.001f};
                    bool stop_all=false;
                    /* The client serializes requests. Its next request supersedes
                     * any pending reply; retransmission is idempotent. */
                    pending_reply=stage_reply(&flight,&req,&context,now,flight_reply,&stop_all);
                    if(req.op==ST_CAL || req.op==ST_STOP) {
                        if(flight.cal.state==CAL_RUNNING && !sampling) {
                            sample_ready=measured_stage_sample(now); sampling=true;
                        }
                        service_flow_cal(context.busy || context.motor_output || flight.control.active);
                    }
                    if(req.op==ST_START || req.op==ST_MODE || req.op==ST_STOP)
                        record_stage_transition(now,false);
                    ++g_integration.rx_commands;
                    if (stop_all) {
                        remote_bench_stop(&bench,REMOTE_EXPLICIT_STOP);
                        record_pid_stop_inputs(now);
                        pid_trial_power_stop(REMOTE_EXPLICIT_STOP);
                        pid_trial_power_clear_config();
                        motor_output_stop();
                    }
                    if (pending_reply && serial_write_control(flight_reply,pending_reply)) pending_reply=0;
                }
                continue;
            }
            if (!parser.length && !bench.token && byte == '?') {
                ++g_integration.rx_commands;
                (void)serial_write(1, "PONG\r\n", 6);
            }
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
            if (!parser.length && !bench.token && !pid_trial_busy() && byte == 'L')
                g_board_flash.log_request = 1u;
#endif
            struct remote_message request;
            if (remote_frame_feed(&parser, byte, now, &request)) {
                heard=true;
                ++g_integration.rx_commands;
                if (request.kind == 'H' && !bench.armed) bench.token_source ^= microtime_cycles();
                const bool liftoff_lock = stage_param(PARAM_LIFTOFF_MODE) != 0;
                const bool bench_trial_op = request.kind == 'H' || request.kind == 'A' || request.kind == 'R' ||
                    request.kind == 'U' || request.kind == 'T' || request.kind == 'D' || request.kind == 'N';
                struct remote_message reply;
                if ((flight.control.active || flight.cal.state==CAL_RUNNING) && request.kind != 'S') {
                    reply=(struct remote_message){.kind='e'};
                    if (!request.value && remote_setting(request,&reply)) { /* read-only */ }
                } else if (liftoff_lock && bench_trial_op) {
                    /* Production Lift off mode blocks R&D bench/PID-trial runs while
                     * keeping maintenance ('G'/'I'/'F'/'S'/'C'/'J'/'M'/'O'/'P'/'X'/'Z') open. */
                    reply = (struct remote_message){.kind = 'e'};
                } else if (request.kind == 'Q' && !request.token && !bench.armed) {
                    probe_stream = true;
                    quiet_since = now;
                    reply = (struct remote_message){'q', 0, now, request.stamp};
                } else if (request.kind == 'U' && !bench.token && !bench.armed && g_battery_cells == 3u) {
                    reply = pid_trial_power_setting(request);
                } else if (request.kind == 'T' && !bench.token && !bench.armed && g_battery_cells == 3u) {
                    reply = pid_trial_hold_setting(request);
                } else if (request.kind == 'D' && !bench.token && !bench.armed && !request.token && !request.stamp &&
                           request.value >= 1u && request.value <= 3u) {
                    const uint16_t id = pid_trial_gyro_start(request.value - 1u, now);
                    reply = id ? (struct remote_message){'d',request.value,id,0} : (struct remote_message){.kind='e'};
                } else if (request.kind == 'N') {
                    reply=pid_trial_start_request(&bench,request,&pid_imu,(uint16_t)power.vin_prot_mv,
                                                  now,guard_reason,ch8_allowed);
                } else if ((request.kind == 'G' || request.kind == 'I' || request.kind == 'Y' || request.kind == 'K') &&
                           (request.kind == 'G' || !request.token) && !bench.armed && !bench.token) {
                    reply = (struct remote_message){.kind = 'e'};
                    if (request.kind == 'G') {
                        enum pid_gain_change change = pid_trial_set_gains(request.value, (uint16_t)request.token,
                            (uint16_t)(request.token >> 16), request.stamp);
                        if (change == PID_GAINS_CHANGED) flight.setup.gains_verified=false;
                        if (change != PID_GAINS_REJECTED)
                            reply = (struct remote_message){'g', request.value, request.token, request.stamp};
                    }
                    if (request.kind == 'I' && !request.stamp && request.value < 9u)
                        reply = (struct remote_message){'i', request.value, 0, pid_trial_get_gain(request.value)};
                    if (!liftoff_lock && request.kind == 'Y' && request.value >= 1u && request.value <= 3u && g_battery_cells == 3u) {
                        const uint16_t id = pid_trial_start(request.value - 1u, (int16_t)request.stamp, now);
                        if (id) reply = (struct remote_message){'y', request.value, id, request.stamp};
                    }
                    if (request.kind == 'K' && !request.stamp) {
                        const uint16_t id = pid_trial_recall(request.value, now);
                        if (id) reply = (struct remote_message){'k', request.value, id, 0};
                    }
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
                } else if (request.kind == 'F' && !bench.armed && !bench.token && !pid_trial_busy()) {
                    /* value: record k (1 newest .. 48); token: first row; stamp: row-type mask (0 all). */
                    const uint32_t sequence = request.value >= 1u && request.value <= STAGE_FREC_LIST ?
                        flight_rec_export(request.value, request.token, request.stamp) : 0u;
                    reply = sequence ? (struct remote_message){'f', request.value, sequence, 0} :
                                       (struct remote_message){.kind = 'e'};
#endif
                } else if (request.kind == 'R' && request.value) {
                    remote_bench_stop(&bench, REMOTE_EXPLICIT_STOP);
                    reply = (struct remote_message){.kind = 'e', .value = REMOTE_EXPLICIT_STOP};
                } else if (pid_trial_busy() && request.kind != 'S' &&
                           !(pid_trial_power_active() && request.kind == 'R')) {
                    reply = (struct remote_message){.kind = 'e'};
                } else if (!bench.armed && remote_setting(request, &reply)) {
                    if (request.value) remote_bench_stop(&bench, REMOTE_SAFE);
                } else {
                    reply = remote_bench_request(&bench, request, now, allowed);
                }
                if ((request.kind=='H' && reply.kind=='h' && !reply.value) ||
                    (request.kind=='A' && reply.kind=='e' && reply.value==REMOTE_SAFE))
                    reply.stamp=(uint16_t)(!ch8_allowed?REMOTE_RC_STOP:guard_reason);
                if (request.kind == 'S') {
                    flight.test_motor=0;
                    record_pid_stop_inputs(now);
                    pid_trial_power_stop(REMOTE_EXPLICIT_STOP);
                    if(flight.cal.state==CAL_RUNNING) {
                        flight.cal=(struct stage_flow_cal){0};
                        service_flow_cal(false);
                    }
                    /* In an airborne height stage STOP lands; the switch cuts. */
                    const bool ended=stage_stop(&flight);
                    record_stage_transition(now,false);
                    pid_trial_power_clear_config();
                    if (ended) motor_output_stop();
                }
                uint8_t frame[REMOTE_FRAME_SIZE];
                remote_frame_encode(frame, reply);
                serial_control_only(bench.token != 0u || probe_stream);
                if (!serial_write_control((const char *)frame, sizeof frame) && bench.armed)
                    remote_bench_stop(&bench, REMOTE_IO_FAULT);
            }
        }
        (void)remote_bench_poll(&bench, now, allowed);
        uint16_t commands[4] = {0};
        /* Single-motor check: ends on its own after the requested time, and on any
         * other activity, power fault, CH8 stop or explicit stop. */
        if (flight.test_motor && (flight.control.active || pid_trial_busy() || bench.armed || bench.token ||
            (int32_t)(now-flight.test_until)>=0 || !stage_power_ok || kill_asserted)) flight.test_motor=0;
#if defined(STAGE_INPUT_CELL_V) || defined(STAGE_HOVER_CELL_REF)
        /* Voltage compensation of hover thrust: volts per cell, 0 when stale/invalid. */
        flight.input.cell_v=now-power_tick<=MOTOR_POWER_RUN_AGE_MS && (power.flags&ESC_VIN_VALID) && g_battery_cells ?
            .001f*(float)power.vin_prot_mv/(float)g_battery_cells : 0.f;
#endif
        const unsigned battery=stage_battery_check(&flight,now);
        {   /* v3.5 Step 8 Lift off standalone supervisor: manages boot SWD-low
             * latch, continuous pre-arm status (RGB7/RGB8/OLED) and arming without PC. */
            struct stage_context lo_ctx = {.busy=bench.armed || bench.token || pid_trial_busy(),
                .motor_output=motor_output_active_mask()!=0,
                .power_ok=stage_power_ok, .kill_active=kill_asserted || flight.radio_held,
                .accel_calibrated=(cal.stored.flags&SENSOR_CAL_ACCEL)!=0u ? 1 : -1,
                .gyro_bias_ok=pid_imu.valid ? 1 : -1, .have_i2c=true,
                .i2c_errors=g_i2c.nacks+g_i2c.timeouts+g_i2c.stuck+g_i2c.bus_errors,
                .start_block=!platform_live_allowed() ? STAGE_RESET_UNCONFIRMED :
                    g_board_clock.source==BOARD_CLOCK_HSI_ONLY ? STAGE_CLOCK_FAULT : 0u};
            for(unsigned i=0;i<3;i++) lo_ctx.rate[i]=(struct rate_pid_gains){
                pid_trial_get_gain(i*3)*.001f,pid_trial_get_gain(i*3+1)*.001f,pid_trial_get_gain(i*3+2)*.001f};
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
            int32_t lo_rec_block[2];
            if (stage_param(PARAM_LIFTOFF_MODE)!=0 && !stage_param(PARAM_LIFTOFF_RING_OVERWRITE)) {
                uint32_t seq, bytes;
                if (!flight_rec_space(&seq, &bytes)) {
                    lo_rec_block[0]=(int32_t)seq; lo_rec_block[1]=(int32_t)bytes;
                    lo_ctx.record_block=lo_rec_block;
                }
            }
#endif
            const bool lo_was_active = flight.control.active;
            const uint8_t lo_cue = stage_liftoff_tick(&flight, &lo_ctx, now);
            if (!lo_was_active && flight.control.active) record_stage_transition(now, false);
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
            if (lo_cue && stage_param(PARAM_LIFTOFF_BEEP)) {
                const uint16_t lo_ms = (lo_cue & STAGE_LO_CUE_REFUSED) ? 320u :
                                       (lo_cue & STAGE_LO_CUE_ARMED) ? 140u : 60u;
                (void)board_bench_tone(lo_ms);
            }
#else
            (void)lo_cue;
#endif
        }
        if (flight.control.active) {
            const uint32_t start=microtime_cycles();
            stage_service(&flight,now,(battery&STAGE_BATTERY_LAND)!=0u,sample_ready);
            record_stage_transition(now,flight.takeover_high);
            stage_commands(&flight,commands);
            add_stage_work(&stage_work.control,start,sample_ready);
        } else if (pid_trial_power_active()) {
            const enum remote_stop_reason reason = bench.armed ?
                pid_trial_power_tick(&pid_imu, now, commands) : bench.reason;
            if (reason != REMOTE_SAFE) {
                motor_output_stop();
                remote_bench_stop(&bench, reason);
                record_pid_stop_inputs(now);
                pid_trial_power_stop(reason);
            }
        } else if (flight.test_motor) {
            commands[flight.test_motor-1u]=DSHOT_BENCH_THROTTLE;
        }
        {   /* Controller events: beeper, event rows; run edges and hover. */
            const uint16_t events=stage_take_events(&flight);
            record_event(now,events);
            const struct beeper_state beep_state={.active=flight.control.active,
                .rc_loss=flight.control.rc_loss,.on_ground=flight.control.on_ground};
            const uint16_t tone=beeper_update(&beeper,events,&beep_state,now);
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
            if(tone && !board_bench_tone(tone)) beeper_retry(&beeper,now);
#else
            (void)tone;
#endif
            track_run();
            bool spinning = false;
            for (unsigned i = 0; i < 4u; ++i) spinning = spinning || commands[i] != 0u;
            static uint32_t last_bt_ms, ui_reboot_since;
            static bool bt_seen, ui_reboot_armed;
            static uint8_t trim_seen, reboot_seen;
            if (heard) { last_bt_ms = now; bt_seen = true; }
            const bool bt_ok = bt_seen && (uint32_t)(now - last_bt_ms) <= 2500u;
            const bool idle_now = !flight.control.active && !spinning && !pid_trial_busy() &&
                                  !bench.armed && !motor_output_active_mask() && !flight.test_motor;
            ui_idle = idle_now;
            if (ui_trim_req != trim_seen) {
                trim_seen = ui_trim_req;
                const uint8_t res = idle_now ? board_level_trim(now) : UI_RES_BUSY;
                ui_result_code = res;
                ui_result_seq = (uint8_t)(ui_result_seq + 1u);
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
                (void)board_bench_tone(res == UI_RES_TRIM_OK ? 80u : 240u);
#endif
            }
            if (ui_reboot_req != reboot_seen) {
                reboot_seen = ui_reboot_req;
                if (!idle_now) {
                    ui_reboot_armed = false;
                    ui_result_code = UI_RES_BUSY;
                    ui_result_seq = (uint8_t)(ui_result_seq + 1u);
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
                    (void)board_bench_tone(240u);
#endif
                } else {
                    ui_reboot_armed = true;
                    ui_reboot_since = now;
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
                    (void)board_bench_tone(80u);
#endif
                }
            }
            struct rc_snapshot rc_ui;
            OS_ENTER_CRITICAL();
            rc_ui = g_rc;
            OS_EXIT_CRITICAL();
            const bool rx_raw = rc_fresh(now, rc_ui.last_tick, rc_ui.valid) && !rc_is_failsafe(&rc_ui);
            bool raw_swd = false;
            uint8_t raw_swa = 3u;
            if (!sampling) raw_rc_switches(&rc_ui, rx_raw, &raw_swd, &raw_swa);
            const bool rx_ok = sampling ? flight.input.rc_ok : rx_raw;
            const bool rx_held = sampling ? flight.radio_held : false;
            const bool swd_high = sampling ? flight.arm_high : raw_swd;
            publish_ui(now, &power, power_tick, events, spinning, sampling, idle_now, rx_ok, rx_held, swd_high, raw_swa, bt_ok);
            if (ui_reboot_armed) {
                if (!idle_now) ui_reboot_armed = false;
                else if ((uint32_t)(now - ui_reboot_since) >= 250u &&
                         (!settings_busy() || ((uint32_t)(now - ui_reboot_since) >= 2000u && !settings_saving())))
                    soft_reboot();
            }
        }
        record_flight(now, commands);
        service_link_baud(now,!hc05_owns && !flight.control.active && !bench.token && !bench.armed && !pid_trial_busy() &&
                          !flight.test_motor,heard);
        uint8_t active=0;
        for(unsigned i=0;i<4;i++) if(commands[i]) active|=(uint8_t)(1u<<i);
        struct motor_bench state = {
            .phase = bench.armed ? BENCH_REMOTE_ARMED : BENCH_REMOTE_SAFE,
            .since_ms = boot,
            .pulse_us = active ? MOTOR_TEST_US : MOTOR_MIN_US
        };
        if (now - boot < MOTOR_ARM_MS) state.phase = BENCH_ARMING;
        else if (bench.reason == REMOTE_LINK_LOST) state.phase = BENCH_REMOTE_LOST;
        if (active) {
            state.phase = BENCH_RUNNING;
            while (!(active & (1u << state.selected))) ++state.selected;
        }
        attitude_bias_hold = active || flight.control.active || pid_trial_busy() || bench.token || bench.armed || flight.test_motor;
        if (motor_output_write_commands(commands, now)) {
            if (sample_ready) timing_add(&lat_control, microtime_cycles() - consumed_sample_cycles);
            pid_trial_power_applied(motor_output_applied());
        } else {
            motor_output_stop();
            remote_bench_stop(&bench, REMOTE_IO_FAULT);
            record_pid_stop_inputs(now);
            pid_trial_power_stop(REMOTE_IO_FAULT);
            stage_disarm(&flight,STAGE_POWER_FAULT);
            record_stage_transition(now,false);
            active = 0;
            state.phase = BENCH_REMOTE_SAFE;
            state.pulse_us = MOTOR_MIN_US;
        }
        serial_control_only(bench.token != 0u || probe_stream);
        g_remote_bench = bench;
        g_motor=state; ++g_motor_updates;
        const bool led = active != 0u || now % 1000u < 120u;
        if (g_app.led_on!=(uint32_t)led) ++g_app.led_transitions;
        g_app.led_on=led; g_app.mode=(uint32_t)state.phase; board_led_write(led);
        /* Watchdog: fed here only while the sensor and receiver loops turn. */
        platform_checkin(PLATFORM_TASK_CONTROL, now);
        platform_service(now, flight.control.active ? (uint8_t)(flight.control.mode + 1u) : 0u);
        if (stage_param(PARAM_CONTROL_TRIGGER)) {
            /* Woken by the next IMU sample, or after the 2 ms period at the
             * latest. Posts that came while this pass ran are dropped: the
             * sample they announce is the one this pass already used, or the
             * next pass picks the newest anyway. */
            INT8U error;
            OSSemPend(control_event, MOTOR_OUTPUT_PERIOD_MS, &error);
            while (OSSemAccept(control_event) > 0u) {}
        } else {
            OSTimeDly(MOTOR_OUTPUT_PERIOD_MS);
        }
    }
}
/* Drains the receiver capture ring every 2 ms (SBUS or PPM) and publishes one
 * CH1-CH8 snapshot for the controller, CH8 stop and telemetry. */
static void rc_task(void *arg)
{
    (void)arg;
    for (;;) {
        OSTimeDly(2u);
        platform_checkin(PLATFORM_TASK_RECEIVER, OSTimeGet());
#if RC_MODE_PPM
        const struct rc_snapshot sample=ppm_capture_snapshot();
#else
        const struct rc_snapshot sample=sbus_capture_snapshot();
#endif
        OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL(); g_rc=sample; OS_EXIT_CRITICAL();
        ++g_integration.rc_cycles;
    }
}

static void notify_attitude(void)
{
    const INT8U error = OSSemPost(attitude_event);
    if (error != OS_ERR_NONE) app_panic(0x910u | error);
}

static void sensor_task(void *arg)
{
    struct sensor_snapshot sample={0};
    struct attitude_filter filter={0};
    struct baro_cycle baro = {0};
    uint32_t baro_due = 0u;
    uint32_t next=OSTimeGet(), retry=next, imu_retry_at=next, imu_next=next;
    bool imu_irq_available = false;
    bool fifo_active = false;
    /* A single failed IMU transfer (EMI/NACK) is retried immediately before
     * counting toward IMU_FAIL_LIMIT consecutive failures. */
    enum { IMU_FAIL_LIMIT = 3 };
    unsigned imu_failures = 0;
    bool imu_retry = false;
    /* In-flight IMU recovery: after IMU_FAIL_LIMIT failed reads, keep attitude
     * quaternion and gyro bias intact, run I2C bus recovery and reconfigure
     * the MPU6050 every IMU_REINIT_MS until it answers, then bridge the gap
     * in attitude.c. Fall back to full reset only after IMU_RECOVER_LIMIT_MS. */
    enum { IMU_RECOVER_LIMIT_MS = 1000 };
    bool imu_recovering = false;
    uint32_t imu_lost_ms = 0, imu_reinit_at = 0;
    unsigned imu_discard = 0; /* samples still to drop after a power-loss restart */
    struct vib_stats vib = {0};
    uint32_t cal_seen = 0;
    (void)arg;
    for (;;) {
        bool imu_fresh = false; /* a new IMU sample this pass: wake the control (v3.2) */
        uint32_t now=OSTimeGet();
        /* Watchdog: the loop is turning (whatever the sensors answer). */
        platform_checkin(PLATFORM_TASK_SENSOR, now);
        if (sensor_cal_generation != cal_seen) {
            /* A new accelerometer calibration (ACAL save, boot copy). */
            struct sensor_calibration c;
            OS_CPU_SR cpu_sr;
            OS_ENTER_CRITICAL(); c = sensor_cal_shared; cal_seen = sensor_cal_generation; OS_EXIT_CRITICAL();
            attitude_accel_calibration((c.flags & SENSOR_CAL_ACCEL) != 0u, c.accel_bias, c.accel_scale);
        }
        const bool fifo = gyro_trace_service(now, microtime_cycles());
        if (fifo != fifo_active) {
            fifo_active = fifo;
            next=now;
            imu_next=now;
            attitude_irq_configure(ATTITUDE_IMU_EDGE, !fifo && imu_irq_available &&
                                   (sample.ready_mask & SENSOR_MPU), true);
        }
        if (gyro_trace_restore_failed()) {
            sample.ready_mask &= ~SENSOR_MPU;
            sample.valid_mask &= ~SENSOR_MPU;
            sample.attitude.valid = false;
            filter = (struct attitude_filter){0};
        }
        const bool periodic = (int32_t)(now - next) >= 0;
        if (periodic) next = now + (fifo_active ? IMU_PERIOD_MS : SENSOR_PERIOD_MS);
        const bool imu_polled = !fifo_active && (!ENABLE_IMU_IRQ || !imu_irq_available) &&
                                (sample.ready_mask & SENSOR_MPU) != 0u;
        const bool imu_poll_due = imu_polled && (int32_t)(now - imu_next) >= 0;
        if (imu_poll_due) {
            imu_next = (int32_t)(now - imu_next) > (int32_t)(2u * IMU_PERIOD_MS)
                     ? now + IMU_PERIOD_MS : imu_next + IMU_PERIOD_MS;
        }
        const bool imu_catchup = imu_retry && (int32_t)(now - imu_retry_at) >= 0;
        /* Data-ready edges drive the IMU at IMU_RATE_HZ when ENABLE_IMU_IRQ=1;
         * with ENABLE_IMU_IRQ=0 (4-wire I2C GY-87/GY-86), imu_next polls at IMU_RATE_HZ. */
        const uint8_t edges = attitude_irq_take();
        if (imu_recovering && (int32_t)(now - imu_reinit_at) >= 0) {
            (void)hw_i2c_recover();
            uint8_t was_reset = 0;
            uint8_t error = MPU6050_ReconfigureReport(&was_reset);
            if (!error) error = MPU6050_EnableBypass();
            sample.last_error[0] = error;
            if (!error && was_reset) {
                /* If the chip lost power, discard the first 10 settling samples
                 * (~40 ms per PS-MPU-6000A) and re-initialize the magnetometer. */
                imu_discard = 10u;
                ++g_imu_power_resets;
                sample.ready_mask &= ~SENSOR_MAG; sample.valid_mask &= ~SENSOR_MAG;
                attitude_irq_configure(ATTITUDE_MAG_EDGE, false, true);
                retry = OSTimeGet();
            }
            if (!error) {
                imu_recovering = false;
                sample.ready_mask |= SENSOR_MPU;
                const bool mpu_int_ok = !attitude_mpu_enable_interrupt();
#if ENABLE_IMU_IRQ
                imu_irq_available = mpu_int_ok;
                attitude_irq_configure(ATTITUDE_IMU_EDGE, !fifo_active && imu_irq_available, true);
#else
                (void)mpu_int_ok;
                imu_irq_available = false;
                imu_next = OSTimeGet() + 1u;
#endif
                imu_failures = 0;
                imu_retry = true; imu_retry_at = OSTimeGet() + 1u; /* read at once */
            } else if (OSTimeGet() - imu_lost_ms >= IMU_RECOVER_LIMIT_MS) {
                /* Gone for good: the old full reset (filter cleared, re-biased at rest). */
                imu_recovering = false;
                filter = (struct attitude_filter){0};
                sample.attitude = (struct attitude_sample){0};
                retry = OSTimeGet();
            } else {
                ++sample.errors[0];
                imu_reinit_at = OSTimeGet() + (uint32_t)stage_param(PARAM_IMU_REINIT_MS);
            }
        }
        if (sample.ready_mask!=SENSOR_ALL && (int32_t)(now-retry)>=0) {
            uint8_t error;
            if (!(sample.ready_mask&SENSOR_MPU) && !imu_recovering) {
                error=MPU6050_Init(); /* 100 ms reset wait: the longest step of this loop */
                platform_checkin(PLATFORM_TASK_SENSOR, OSTimeGet());
                if (!error) error=MPU6050_EnableBypass();
                sample.last_error[0]=error;
                if (!error) {
                    sample.ready_mask |= SENSOR_MPU;
                    const bool mpu_int_ok = !attitude_mpu_enable_interrupt();
#if ENABLE_IMU_IRQ
                    imu_irq_available = mpu_int_ok;
                    attitude_irq_configure(ATTITUDE_IMU_EDGE, !fifo_active && imu_irq_available, true);
#else
                    (void)mpu_int_ok;
                    imu_irq_available = false;
                    imu_next = OSTimeGet();
#endif
                } else ++sample.errors[0];
            }
            if (!(sample.ready_mask&SENSOR_MAG)) {
                platform_checkin(PLATFORM_TASK_SENSOR, OSTimeGet());
                g_attitude_mag = attitude_mag_init();
                sample.last_error[1] = g_attitude_mag == ATTITUDE_MAG_NONE;
                if (g_attitude_mag != ATTITUDE_MAG_NONE) {
                    sample.ready_mask |= SENSOR_MAG;
                    attitude_irq_configure(ATTITUDE_MAG_EDGE, true, g_attitude_mag == ATTITUDE_QMC5883L);
                } else ++sample.errors[1];
            }
            if (!(sample.ready_mask&SENSOR_BARO)) {
                platform_checkin(PLATFORM_TASK_SENSOR, OSTimeGet());
                g_attitude_baro = attitude_baro_init();
                sample.last_error[2] = g_attitude_baro == ATTITUDE_BARO_NONE;
                if (g_attitude_baro != ATTITUDE_BARO_NONE) sample.ready_mask|=SENSOR_BARO;
                else ++sample.errors[2];
            }
            retry=OSTimeGet()+SENSOR_RETRY_MS;
        }
        for (unsigned device=0;device<3;++device) {
            uint32_t bit=1u<<device;
            if (!(sample.ready_mask&bit)) continue;
            if (device == 0u && fifo_active && !periodic) continue;
            /* BMP180: conversions back to back (gy87.h), not paced by the
             * 50 ms pass; MS5611 keeps its blocking read on the pass. */
            if (device == 2u && (baro.phase != BARO_IDLE || g_attitude_baro == ATTITUDE_BMP180)) {
                if ((int32_t)(OSTimeGet() - baro_due) < 0) continue;
            } else if (!periodic && !(edges&bit) && !(device == 0u && (imu_catchup || imu_poll_due))) continue;
            uint8_t error;
            if (device==0) {
                int16_t accel[3], gyro[3];
                imu_retry = false;
                /* Sample timestamp from the data-ready edge DWT capture; a
                 * catch-up read falls back to read start time. */
                uint32_t edge_cycles = microtime_cycles(), edge_tick = OSTimeGet();
                const bool edge = (edges & ATTITUDE_IMU_EDGE) && attitude_irq_imu_stamp(&edge_cycles, &edge_tick);
                error = (edges & ATTITUDE_IMU_EDGE) ? MPU6050_ReadAccelGyroOnReady(accel, gyro)
                                                   : MPU6050_ReadAccelGyro(accel, gyro);
                if (!error) imu_failures = 0;
                else if (error != GY86_NOT_READY && ++imu_failures < IMU_FAIL_LIMIT) {
                    ++sample.errors[0];
                    sample.last_error[0] = error;
                    imu_retry = true;
                    imu_retry_at = OSTimeGet() + 1u;
                    continue;
                }
                if (!error && imu_discard) { --imu_discard; continue; }
                if (!error) {
                    const uint32_t started = microtime_cycles();
                    if (edge) timing_add(&lat_read, started - edge_cycles);
                    filter.bias_track = !attitude_bias_hold;
                    attitude_update(&filter, accel, gyro, edge_cycles, &sample.attitude);
                    const uint32_t spent = microtime_cycles() - started;
                    if (spent > g_fusion_max_cycles) g_fusion_max_cycles = spent;
                    g_fusion_total_cycles += spent;
                    ++g_fusion_updates;
                    sample.data.accel_x=accel[0]; sample.data.accel_y=accel[1]; sample.data.accel_z=accel[2];
                    sample.data.gyro_x=gyro[0]; sample.data.gyro_y=gyro[1]; sample.data.gyro_z=gyro[2];
                    const uint32_t stamp = edge_tick;
                    struct pid_imu measured = {.tick = stamp, .valid = filter.valid && filter.bias_ready,
                                               .cycles = edge_cycles};
                    for (unsigned i = 0; i < 4; ++i) measured.q[i] = filter.q[i];
                    for (unsigned i = 0; i < 3; ++i)
                        measured.radians[i] = (gyro[i] - filter.gyro_bias[i]) *
                            ((i == 0u ? 1.0f : -1.0f) * (.01745329252f / MPU6050_GYRO_LSB_PER_DPS));
                    OS_CPU_SR cpu_sr;
                    vib_sample(&vib, accel, IMU_RATE_HZ, 1.0f / MPU6050_ACCEL_LSB_PER_G);
                    OS_ENTER_CRITICAL();
                    pid_imu = measured;
                    for (unsigned i = 0; i < 3; ++i) { imu_extra.accel[i] = accel[i]; imu_extra.vib[i] = vib.std[i]; }
                    imu_extra.temperature_raw = MPU6050_TemperatureRaw();
                    imu_extra.clip = vib.clip; imu_extra.tick = stamp;
                    OS_EXIT_CRITICAL();
                    pid_trial_read_gyro(gyro, filter.gyro_bias, filter.bias_ready, stamp);
                    imu_fresh = true;
                }
            } else if (device==1) {
                int16_t mag[3]; error=attitude_mag_read(g_attitude_mag,mag);
                if (!error) { sample.data.mag_x=mag[0]; sample.data.mag_y=mag[1]; sample.data.mag_z=mag[2]; }
            } else {
                int32_t temp, pressure;
                baro.now_ms = OSTimeGet();
                error=attitude_baro_step(g_attitude_baro,&baro,&temp,&pressure);
                if (error == GY86_NOT_READY) {
                    /* Temperature 4.5 ms, pressure at OSS 3 25.5 ms (gy87.h). */
                    baro_due = OSTimeGet() + (baro.phase == BARO_WAIT_PRESSURE ? BMP180_PRESSURE_MS : BMP180_CONVERSION_MS);
                    continue;
                }
                if (!error) { sample.data.temperature=temp; sample.data.pressure=pressure; }
            }
            sample.last_error[device]=error;
            if (!error) { sample.valid_mask|=bit; sample.good_tick[device]=OSTimeGet(); }
            else if (device<2u && error==GY86_NOT_READY) {
                if (device == 0u && imu_polled) imu_next = OSTimeGet() + 1u;
                if (OSTimeGet() - sample.good_tick[device] > 3u * SENSOR_PERIOD_MS) {
                    sample.valid_mask &= ~bit;
                    if (device == 0u) sample.attitude.valid = false;
                }
            } else {
                ++sample.errors[device];
                sample.ready_mask &= ~bit;
                sample.valid_mask &= ~bit;
                if (device == 0u && !fifo_active) {
                    /* Keep the filter; clear the bus and reconfigure (above). */
                    sample.attitude.valid = false;
                    imu_failures = 0;
                    imu_retry = false;
                    if (!imu_recovering) imu_lost_ms = OSTimeGet();
                    imu_recovering = true;
                    imu_reinit_at = OSTimeGet();
                } else if (device == 0u) {
                    filter = (struct attitude_filter){0};
                    sample.attitude = (struct attitude_sample){0};
                    imu_failures = 0;
                    imu_retry = false;
                }
                if (device < 2u) attitude_irq_configure(bit, false, true);
            }
        }
        sample.tick=OSTimeGet(); ++sample.sequence;
        OS_CPU_SR cpu_sr; OS_ENTER_CRITICAL(); g_sensor=sample; OS_EXIT_CRITICAL();
        ++g_integration.sensor_cycles;
        /* v3.2: the sample is published; the control (priority 6, above this
         * task) preempts right here and runs on it. */
        if (imu_fresh && stage_param(PARAM_CONTROL_TRIGGER)) (void)OSSemPost(control_event);
        uint32_t wake = next;
        const bool imu_polled_now = !fifo_active && (!ENABLE_IMU_IRQ || !imu_irq_available) &&
                                    (sample.ready_mask & SENSOR_MPU) != 0u;
        if (imu_polled_now && (int32_t)(imu_next - wake) < 0) wake = imu_next;
        if ((baro.phase != BARO_IDLE || (g_attitude_baro == ATTITUDE_BMP180 && (sample.ready_mask & SENSOR_BARO))) &&
            (int32_t)(baro_due - wake) < 0) wake = baro_due;
        if (imu_retry && (int32_t)(imu_retry_at - wake) < 0) wake = imu_retry_at;
        if (imu_recovering && (int32_t)(imu_reinit_at - wake) < 0) wake = imu_reinit_at;
        const int32_t remaining = (int32_t)(wake - OSTimeGet());
        if (remaining > 0) {
            INT8U error;
            OSSemPend(attitude_event, (uint16_t)remaining, &error);
            if (error != OS_ERR_NONE && error != OS_ERR_TIMEOUT) app_panic(0x920u | error);
        }
    }
}
static void comma_u(struct text_buffer *b,uint32_t v) { text_append(b,","); text_u32(b,v); }
static void comma_i(struct text_buffer *b,int32_t v) { text_append(b,","); text_i32(b,v); }
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
static void flash_telemetry(void)
{
    char line[80] = {0};
    struct text_buffer text = {line, sizeof line, 0};
    text_append(&text, "F");
    comma_u(&text, OSTimeGet());
    comma_u(&text, g_boot_reset_flags);
    comma_u(&text, g_board_flash.jedec_id);
    comma_u(&text, g_board_flash.probe_done);
    comma_u(&text, g_board_flash.probe_result);
    comma_u(&text, g_board_flash.read_result);
    text_append(&text, "\r\n");
    if (!serial_write(1, line, text.length)) ++g_integration.telemetry_dropped;
}
#endif
#if ENABLE_USART6
static void mtf02_task(void *arg)
{
    (void)arg; mtf02_init();
    uint32_t next=OSTimeGet(), count=0;
    for (;;) {
        mtf02_poll(OSTimeGet());
        if (++count%200u==0u) {
            OS_STK_DATA stack;
            if (OSTaskStkChk(MTF02_PRIO,&stack)==OS_ERR_NONE) g_mtf02_diag.stack_free=stack.OSFree;
        }
        wait_period(&next,MTF02_POLL_MS);
    }
}
static void mtf02_telemetry(void)
{
    struct micolink_sample s; (void)mtf02_read(&s);
    struct mtf02_diagnostics d=mtf02_get_diagnostics();
    uint32_t now=OSTimeGet();
    if (d.active_protocol==MTF02_MSP) {
        struct mtf02_msp_sample raw; (void)mtf02_read_msp(&raw);
        char line[200]={0}; struct text_buffer b={line,sizeof line,0};
        text_append(&b,"P"); comma_u(&b,now); comma_u(&b,raw.range_samples);
        comma_u(&b,raw.flow_samples); comma_i(&b,raw.distance_mm);
        comma_i(&b,raw.motion_x); comma_i(&b,raw.motion_y);
        comma_u(&b,raw.range_quality); comma_u(&b,raw.flow_quality);
        comma_u(&b,mtf02_msp_range_valid(&raw,now));
        comma_u(&b,mtf02_msp_flow_valid(&raw,now));
        comma_u(&b,d.uart.rx_bytes); comma_u(&b,d.uart.errors);
        comma_u(&b,d.uart.rx_dropped); comma_u(&b,d.msp.crc_errors);
        text_append(&b,"\r\n");
        if (!serial_write(1,line,b.length)) ++g_integration.telemetry_dropped;
        return;
    }
    char line[240]={0}; struct text_buffer b={line,sizeof line,0};
    text_append(&b,"M"); comma_u(&b,now); comma_u(&b,s.samples);
    comma_u(&b,s.sequence); comma_u(&b,s.sensor_time_ms);
    comma_u(&b,micolink_fresh(&s,now)); comma_u(&b,micolink_range_valid(&s,now));
    comma_u(&b,micolink_flow_valid(&s,now)); comma_u(&b,s.distance_mm);
    comma_i(&b,s.flow_x); comma_i(&b,s.flow_y); comma_u(&b,s.strength);
    comma_u(&b,s.precision); comma_u(&b,s.tof_status); comma_u(&b,s.flow_quality);
    comma_u(&b,s.flow_status); comma_u(&b,d.uart.rx_bytes); comma_u(&b,d.uart.errors);
    comma_u(&b,d.uart.rx_dropped); comma_u(&b,d.protocol.checksum_errors);
    comma_u(&b,d.protocol.length_errors); comma_u(&b,d.protocol.stream_resets);
    text_append(&b,"\r\n");
    if (!serial_write(1,line,b.length)) ++g_integration.telemetry_dropped;
}
#endif
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
static void power_telemetry(void)
{
    struct esc_power_sample power;
    uint32_t tick;
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    power = g_esc_power;
    tick = g_esc_power_tick;
    const struct power_adc_diagnostics adc=g_power_adc;
    OS_EXIT_CRITICAL();
    const uint32_t now = OSTimeGet();
    if (now - tick > MOTOR_POWER_RUN_AGE_MS) power.flags = 0u;

    char line[176] = {0};
    struct text_buffer b = {line, sizeof line, 0};
    text_append(&b, "P");
    comma_u(&b, now);
    comma_u(&b, power.vin_raw);
    comma_u(&b, power.cur_raw);
    comma_u(&b, power.vref_raw);
    comma_u(&b, power.vdda_mv);
    comma_u(&b, power.vin_prot_mv);
    comma_u(&b, power.cur_pin_mv);
    if (power.flags & ESC_CURRENT_CALIBRATED) comma_u(&b, power.current_ma);
    else comma_i(&b, -1);
    comma_u(&b, power.flags);
    comma_u(&b, motor_output_active_mask());
    comma_u(&b, now-tick);
    comma_u(&b, adc.frames);comma_u(&b, adc.errors);comma_u(&b, adc.overruns);
    comma_u(&b, adc.restarts);comma_u(&b, adc.max_irq_cycles);comma_u(&b, adc.running);
    text_append(&b, "\r\n");
    if (!serial_write(1, line, b.length)) ++g_integration.telemetry_dropped;
}
#endif

extern const uint8_t __mcu_ram_reserved, __mcu_ram_bytes, __mcu_image_bytes, __mcu_flash_bytes;

static void resource_telemetry(uint16_t busy, uint16_t imu_hz)
{
    char line[104] = {0};
    struct text_buffer b = {line, sizeof line, 0};
    text_append(&b, "U");
    comma_u(&b, busy);
    comma_u(&b, (uint32_t)(uintptr_t)&__mcu_ram_reserved);
    comma_u(&b, (uint32_t)(uintptr_t)&__mcu_ram_bytes);
    comma_u(&b, (uint32_t)(uintptr_t)&__mcu_image_bytes);
    comma_u(&b, (uint32_t)(uintptr_t)&__mcu_flash_bytes);
    /* Task stack headroom in free bytes in fixed telemetry order (input, motor,
     * sensor, SBUS, Bluetooth, flow, board peripherals, OLED, Flash); free
     * words for all nine plus idle are mirrored in g_integration.stack_free. */
    static const uint8_t order[9] = {INPUT_PRIO, MOTOR_PRIO, SENSOR_PRIO, SBUS_PRIO, BLUETOOTH_PRIO,
        MTF02_PRIO, BOARD_BENCH_PRIO, OLED_TASK_PRIO, FLASH_PRIO_SLOT};
    for (unsigned i = 0; i < 9u; ++i) {
        OS_STK_DATA stack;
        const bool available = OSTaskStkChk((INT8U)order[i], &stack) == OS_ERR_NONE;
        g_integration.stack_free[i] = available ? stack.OSFree : 0u;
        comma_i(&b, available ? (int32_t)(stack.OSFree * sizeof(OS_STK)) : -1);
    }
    {
        OS_STK_DATA stack;
        g_integration.stack_free[9] = OSTaskStkChk(OS_TASK_IDLE_PRIO, &stack) == OS_ERR_NONE ? stack.OSFree : 0u;
    }
    comma_u(&b, imu_hz); /* v2.7: fused IMU samples per second over the same window. */
    text_append(&b, "\r\n");
    (void)serial_write_preview((const char *)line, b.length);
}

static bool receiver_telemetry(const struct rc_snapshot *sample, uint32_t now)
{
    char line[92];
    struct text_buffer text = {line, sizeof line, 0};
    text_append(&text, "R");
    const bool valid = rc_fresh(now, sample->last_tick, sample->valid);
    comma_u(&text, RC_ACTIVE_PROTOCOL);
    comma_u(&text, valid);
    comma_u(&text, sample->sbus_flags);
    comma_u(&text, sample->frames);
    comma_u(&text, sample->rejected);
    comma_u(&text, sample->overruns);
    for (unsigned i = 0; i < 8; ++i) comma_u(&text, valid ? sample->channels[i] : 0u);
    comma_u(&text, ch8_stop_enabled);
    text_append(&text, "\r\n");
    return serial_write_preview(line, text.length);
}

/* Platform telemetry line H (1 Hz):
 * H,1,sysclk_hz,clock_source,hse_wait_us, reset_cause, ack_pending,
 * fault_code, PC, LR, CFSR, HFSR, running_stage, stalled_tasks,
 * consecutive_resets, safe_mode, BOR_LEV, control_latency(cnt/mean/p99/max us),
 * read_latency(cnt/mean/p99/max us), imu_power_resets. */
static void platform_telemetry(void)
{
    char line[200] = {0};
    struct text_buffer b = {line, sizeof line, 0};
    text_append(&b, "H"); comma_u(&b, 1u);
    comma_u(&b, g_board_clock.sysclk_hz); comma_u(&b, g_board_clock.source); comma_u(&b, g_board_clock.hse_wait_us);
    const struct platform_status p = g_platform;
    comma_u(&b, p.cause); comma_u(&b, p.ack_pending); comma_u(&b, p.fault_code); comma_u(&b, p.pc);
    comma_u(&b, p.lr); comma_u(&b, p.cfsr); comma_u(&b, p.hfsr); comma_u(&b, p.running);
    comma_u(&b, p.stale_mask); comma_u(&b, p.consecutive); comma_u(&b, p.safe_mode); comma_u(&b, p.bor_bits);
    uint32_t t[4];
    timing_take(&lat_control, t); for (unsigned i = 0; i < 4u; ++i) comma_u(&b, t[i]);
    timing_take(&lat_read, t); for (unsigned i = 0; i < 4u; ++i) comma_u(&b, t[i]);
    comma_u(&b, g_imu_power_resets);
    text_append(&b, "\r\n");
    if (!serial_write(1, line, b.length)) ++g_integration.telemetry_dropped;
}

static void bluetooth_task(void *arg)
{
    uint32_t wake=OSTimeGet(), next=wake, extras=wake, count=0;
    uint32_t resources = wake + 1200u;
    uint32_t next_receiver = wake + 200u, next_stage_preview=wake;
    struct mcu_load_time previous_usage = mcu_load_now();
    uint32_t previous_fusion = g_fusion_updates, previous_fusion_ms = wake;
    uint16_t imu_hz = 0;
    (void)arg;
    static const char header[]="T,ms,seq,ready,valid,ax,ay,az,gx,gy,gz,mx,my,mz,temp_centiC,pressure_Pa,rx_valid,ch8," MOTOR_TELEMETRY_FIELD ",keys,i2c_err,uart_err,rx_mode,imu_mode,cells,stop_reason\r\n";
    while (g_hc05_setup) OSTimeDly(20);
    (void)serial_write(1,header,sizeof header-1u);
    for (;;) {
        wait_period(&wake, 40u);
        const uint32_t now = OSTimeGet();
        uint16_t busy = 0;
        bool report_usage = false;
        if ((int32_t)(now - resources) >= 0) {
            resources = now + 1000u;
            const struct mcu_load_time current_usage = mcu_load_now();
            report_usage = mcu_load_busy(previous_usage, current_usage, &busy);
            previous_usage = current_usage;
            const uint32_t fusion = g_fusion_updates, span = now - previous_fusion_ms;
            const uint32_t rate = span ? (uint32_t)(((uint64_t)(fusion - previous_fusion) * 1000u + span / 2u) / span) : 0u;
            imu_hz = (uint16_t)(rate > 9999u ? 9999u : rate);
            ui_imu_hz = imu_hz;
            previous_fusion = fusion; previous_fusion_ms = now;
        }
        /* Keep queued telemetry from consuming the command round-trip budget. */
        if (g_remote_bench.token || g_hc05_setup) continue;
        if (pid_trial_busy()) {
            pid_trial_send(now);
            continue;
        }
        struct sensor_snapshot sensor;
        struct rc_snapshot rc;
        struct serial_stats uart=serial_get_stats(1);
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        sensor = g_sensor;
        rc = g_rc;
        OS_EXIT_CRITICAL();
        /* Stage polls slow the stream only on a 9600-baud link (parameter 92 = 96),
         * where a poll took about 2/3 of the link. At 115200 the whole stream is
         * under 2 kB/s of 11.5 kB/s and keeps its normal rates (T 4 Hz, R 2.5 Hz,
         * power and flow 1 Hz): measured, the 9600 throttle left T and R at 1 Hz and
         * power at 0.5 Hz and the station's 1.5 s windows flickered. */
        const bool slow_link=ui_baud<38400u;
        const bool stage_traffic=slow_link && have_stage_query && now-last_stage_query<1500u;
        const bool preview_due=!stage_traffic || (int32_t)(now-next_stage_preview)>=0;
        if (stage_traffic && preview_due) next_stage_preview=now+200u;
        const unsigned preview = preview_due ? g_attitude_preview : REMOTE_PREVIEW_OFF;
        const bool fresh = (sensor.valid_mask & SENSOR_MPU) && now - sensor.good_tick[0] <= 150u;
        const uint16_t sample_tick = (uint16_t)(fresh ? sensor.good_tick[0] : now);
        if (preview == REMOTE_PREVIEW_RAW) {
            const int16_t axes[6] = {sensor.data.accel_x, sensor.data.accel_y, sensor.data.accel_z,
                                    sensor.data.gyro_x, sensor.data.gyro_y, sensor.data.gyro_z};
            uint8_t frame[REMOTE_IMU_FRAME_SIZE];
            remote_imu_encode(frame, sample_tick, (uint8_t)((fresh ? REMOTE_IMU_VALID : 0u) | REMOTE_IMU_GYRO_FS2000), axes);
            (void)serial_write_preview((const char *)frame, sizeof frame);
        } else if (preview == REMOTE_PREVIEW_ATTITUDE) {
            uint8_t frame[REMOTE_ATTITUDE_FRAME_SIZE];
            remote_attitude_encode(frame, sample_tick, fresh && sensor.attitude.valid,
                                   sensor.attitude.bias_ready, sensor.attitude.q);
            (void)serial_write_preview((const char *)frame, sizeof frame);
        }
        if (report_usage) resource_telemetry(busy, imu_hz);
        if ((int32_t)(now-next)<0) {
            if ((int32_t)(now - next_receiver) >= 0 && receiver_telemetry(&rc, now))
                next_receiver = now + (stage_traffic ? 1000u : 400u);
            continue;
        }
        next = now + (stage_traffic ? 1000u :
            preview == REMOTE_PREVIEW_OFF ? TELEMETRY_PERIOD_MS : 2u * TELEMETRY_PERIOD_MS);
        ++count;
        char line[240]={0}; struct text_buffer b={line,sizeof line,0};
        text_append(&b,"T"); comma_u(&b,OSTimeGet()); comma_u(&b,sensor.sequence);
        comma_u(&b,sensor.ready_mask); comma_u(&b,sensor.valid_mask);
        comma_i(&b,sensor.data.accel_x); comma_i(&b,sensor.data.accel_y); comma_i(&b,sensor.data.accel_z);
        comma_i(&b,sensor.data.gyro_x); comma_i(&b,sensor.data.gyro_y); comma_i(&b,sensor.data.gyro_z);
        comma_i(&b,sensor.data.mag_x); comma_i(&b,sensor.data.mag_y); comma_i(&b,sensor.data.mag_z);
        comma_i(&b,sensor.data.temperature); comma_i(&b,sensor.data.pressure);
        comma_u(&b,rc_fresh(OSTimeGet(),rc.last_tick,rc.valid)); comma_u(&b,rc.channels[7]);
        comma_u(&b,motor_output_command(&g_motor)); comma_u(&b,g_integration.external_keys);
        comma_u(&b,g_i2c.nacks+g_i2c.timeouts+g_i2c.stuck+g_i2c.bus_errors); comma_u(&b,uart.errors);
        comma_u(&b,RC_ACTIVE_PROTOCOL);
        /* imu_mode: 1 = I2C polling (no INT/DRDY pins);
         * 2 = data-ready interrupts +-500 deg/s;
         * 3 = data-ready interrupts +-2000 deg/s (16.4 LSB per deg/s, gy86.h). */
        comma_u(&b,!ENABLE_IMU_IRQ ? 1u : (MPU6050_GYRO_FS_SEL == 3u ? 3u : 2u));
        comma_u(&b,g_battery_cells);
        comma_u(&b,g_remote_bench.reason);
        text_append(&b,"\r\n");
        if (!serial_write(1,line,b.length)) ++g_integration.telemetry_dropped;
        g_integration.uart=uart; ++g_integration.telemetry_cycles;
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
        if (count % 16u == 0u) flash_telemetry();
#endif
        if ((int32_t)(now-extras) >= 0) {
            extras = now + (stage_traffic ? 2000u : 1000u);
#if ENABLE_USART6
            mtf02_telemetry(); /* 1 Hz (0.5 Hz with stage polls at 9600). */
#endif
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
            power_telemetry();
#endif
            platform_telemetry();
        }
    }
}
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
/* ADC measures after reverse-protection diode D1; when a battery pack is
 * present (> 6 V, distinguishing pack from 5 V debug supply), add DIODE_DROP_MV
 * (parameter 93) so voltage monitoring reflects pack voltage. */
static void publish_adc_power(const struct esc_power_sample *sample,uint32_t tick)
{
    struct esc_power_sample s=*sample;
    if((s.flags & ESC_VIN_VALID) && s.vin_prot_mv>6000u) s.vin_prot_mv+=(uint32_t)stage_param(PARAM_DIODE_DROP_MV);
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    g_esc_power=s;g_esc_power_tick=tick;++g_esc_power_samples;
    OS_EXIT_CRITICAL();
}

static void board_bench_task(void *arg)
{
    (void)arg;
    board_bench_init();
    OSTimeDly(5u); /* Let ADC1 stabilize before its first sample. */
    for (;;) {
        OS_CPU_SR cpu_sr;
        OS_ENTER_CRITICAL();
        const uint8_t motor_mask = motor_output_active_mask();
        const uint16_t throttle = motor_output_throttle();
        OS_EXIT_CRITICAL();
        board_bench_leds_enable();
        board_bench_motor_throttle(motor_mask, throttle);
        g_board_bench.keys = g_integration.external_keys;
        board_bench_poll();
        OSTimeDly(BUTTON_SAMPLE_MS);
    }
}
#endif
#if defined(ENABLE_OLED) && ENABLE_OLED
/* Screen time left; never zero during a run (live or preview): the screen
 * does not blank in flight whatever the timeout preference. */
static uint32_t screen_remaining(uint32_t now, uint32_t activity)
{
    const uint32_t left = oled_active_remaining_for(now, activity, screen_active_ms());
    return (ui_view.live || ui_view.prompt) && left < OLED_PERIOD_MS ? OLED_PERIOD_MS : left;
}

static void oled_wait_active(uint32_t cycle_start)
{
    const uint32_t activity = oled_activity_tick;
    const uint32_t now = OSTimeGet();
    const uint32_t remaining = screen_remaining(now, activity);
    if (remaining) {
        const uint32_t elapsed = now - cycle_start;
        const uint32_t period_left = elapsed < OLED_PERIOD_MS ? OLED_PERIOD_MS - elapsed : 1u;
        const uint16_t delay = (uint16_t)(remaining < period_left ? remaining : period_left);
        INT8U error;
        OSSemPend(oled_event, delay, &error);
    }
}

static void oled_task(void *arg)
{
    static struct oled_frame frame;
    (void)arg;
    OSTimeDly(100u); /* Allow the module's RC reset to complete. */
    uint32_t retry = OSTimeGet();

    for (;;) {
        const uint32_t activity = oled_activity_tick;
        uint32_t now = OSTimeGet();
        ++g_oled.cycles;
        if (!screen_remaining(now, activity)) {
            if (!g_oled.sleeping) {
                const enum bus_result result = oled_sleep();
                g_oled.last_error = (uint32_t)result;
                g_oled.sleeping = result == BUS_OK;
                if (result != BUS_OK) {
                    g_oled.ready = false;
                    ++g_oled.errors;
                }
            }
            INT8U error;
            OSSemPend(oled_event, g_oled.sleeping ? 0u : OLED_RETRY_MS, &error);
            continue;
        }
        g_oled.sleeping = false;
        if (!g_oled.ready && (int32_t)(now - retry) < 0) {
            oled_wait_active(now);
            continue;
        }

        enum bus_result result = BUS_OK;
        if (!g_oled.ready) {
            i2c3_init();
            result = oled_init();
        }
        if (result == BUS_OK) {
            OS_CPU_SR cpu_sr;
            OS_ENTER_CRITICAL();
            const struct motor_bench motor = g_motor;
            const uint8_t motor_mask = motor_output_active_mask();
            const bool motor_fault = motor_output_fault();
            const bool imu_sample = (g_sensor.valid_mask & SENSOR_MPU) != 0u;
            const uint32_t imu_tick = g_sensor.good_tick[0];
            const uint32_t receiver_tick = g_rc.last_tick;
            const bool receiver_frame = g_rc.valid;
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
            struct esc_power_sample power = g_esc_power;
            const uint32_t power_tick = g_esc_power_tick;
#else
            struct esc_power_sample power = {0};
#endif
            const struct oled_view view = ui_view;
            const unsigned page = ui_page;
            OS_EXIT_CRITICAL();

            const uint32_t snapshot_time = OSTimeGet();
            const bool imu_valid = imu_sample && snapshot_time - imu_tick <= 3u * SENSOR_PERIOD_MS;
            const bool receiver_valid = rc_fresh(snapshot_time, receiver_tick, receiver_frame);
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
            if (snapshot_time - power_tick > 200u) power.flags = 0u;
#endif
            /* Page 1 is the flight page during a run, in Lift off mode, while a
             * warning is latched or a K1/K2 prompt is open, else the bench page. */
            if (page == 0u && !view.live && !view.warning && !view.liftoff && !view.prompt)
                oled_render_status(&frame, &motor, &power, motor_mask, motor_fault,
                                   imu_valid, receiver_valid, g_battery_cells);
            else oled_render_page(&frame, &view, page);
            oled_set_frame(&frame);

            unsigned pages;
            const uint32_t started = microtime_cycles();
            result = oled_flush(&pages);
            const uint32_t elapsed = microtime_cycles() - started;
            if (elapsed > g_oled.max_flush_cycles) g_oled.max_flush_cycles = elapsed;
            g_oled.pages += pages;
            if (result == BUS_OK && pages) ++g_oled.frames;
        }
        g_oled.ready = result == BUS_OK;
        g_oled.last_error = (uint32_t)result;
        if (result != BUS_OK) {
            ++g_oled.errors;
            retry = OSTimeGet() + OLED_RETRY_MS;
        }
        oled_wait_active(now);
    }
}
#endif

static void create(void (*task)(void *),OS_STK *stack,uint16_t size,uint8_t priority,const char *name)
{
    INT8U error=OSTaskCreateExt(task,0,&stack[size-1u],priority,priority,stack,size,0,
                              OS_TASK_OPT_STK_CHK|OS_TASK_OPT_STK_CLR);
    if (error!=OS_ERR_NONE) app_panic(0x300u|error);
    OSTaskNameSet(priority,(INT8U *)name,&error);
    if (error!=OS_ERR_NONE) app_panic(0x400u|error);
}
int main(void)
{
    const uint32_t reset = MMIO32(0x40023874u);
    MMIO32(0x40023874u) = (reset & 1u) | (1u << 24); /* Clear history for the next boot. */
    board_init(); motor_output_init(); Delay_Init(); GY86_I2C_Init();
    /* Boot log word: RCC_CSR reset flags in bits 31..25; bits 1..0 the clock
     * source (board.h: 1 crystal, 2 internal after a crystal failure, 0 PLL
     * failure), so a crystal fault is also kept in the Flash event log. */
    platform_boot(reset);
    /* bits 3..2 BOR_LEV (0 = 2.70 V), bits 6..4 the reset cause
     * (platform_guard.h), bit 7 awaiting confirmation. */
    g_boot_reset_flags = (reset & 0xfe000000u) | (g_board_clock.source & 3u) | (uint32_t)(g_platform.bor_bits & 3u) << 2 |
                         (uint32_t)(g_platform.cause & 7u) << 4 | (g_platform.ack_pending ? 0x80u : 0u);
    mcu_load_enable();
    OSInit(); attitude_event=OSSemCreate(0);
    if (!attitude_event) app_panic(1);
    control_event=OSSemCreate(0);
    if (!control_event) app_panic(1);
#if defined(ENABLE_OLED) && ENABLE_OLED
    oled_event = OSSemCreate(0);
    if (!oled_event) app_panic(1);
#endif
    attitude_irq_init(notify_attitude);
    create(input_task,input_stack,256,INPUT_PRIO,"Input");
    create(motor_task,motor_stack,MOTOR_STACK_WORDS,MOTOR_PRIO,"RemoteMotor");
    /* The attitude sensor runs above the receiver drain so data-ready reads
     * run with low latency while the capture ring absorbs sensor jitter. */
    create(sensor_task,sensor_stack,384,SENSOR_PRIO,"GY86");
#if RC_MODE_PPM
    create(rc_task,rc_stack,256,SBUS_PRIO,"PPM");
#else
    create(rc_task,rc_stack,256,SBUS_PRIO,"SBUS");
#endif
    create(bluetooth_task,bluetooth_stack,BLUETOOTH_STACK_WORDS,BLUETOOTH_PRIO,"Bluetooth");
    USART1_Init(BLUETOOTH_BAUD);
#if ENABLE_USART6
    create(mtf02_task,mtf02_stack,MTF02_STACK_WORDS,MTF02_PRIO,"MTF02P");
#endif
#if defined(ENABLE_BOARD_BENCH) && ENABLE_BOARD_BENCH
    power_adc_set_notify(publish_adc_power);
    g_board_bench.task_error = OSTaskCreateExt(board_bench_task, 0,
        &board_bench_stack[BOARD_BENCH_STACK_WORDS - 1u], BOARD_BENCH_PRIO,
        BOARD_BENCH_PRIO, board_bench_stack, BOARD_BENCH_STACK_WORDS, 0,
        OS_TASK_OPT_STK_CHK | OS_TASK_OPT_STK_CLR);
#endif
#if defined(ENABLE_OLED) && ENABLE_OLED
    g_oled.task_error = OSTaskCreateExt(oled_task, 0, &oled_stack[OLED_STACK_WORDS - 1u],
                                       OLED_TASK_PRIO, OLED_TASK_PRIO, oled_stack, OLED_STACK_WORDS,
                                       0, OS_TASK_OPT_STK_CHK | OS_TASK_OPT_STK_CLR);
#endif
#if defined(ENABLE_BOARD_FLASH) && ENABLE_BOARD_FLASH
    board_flash_start();
#endif
#if RC_MODE_PPM
    ppm_capture_start();
#else
    sbus_capture_start();
#endif
    g_app.magic=0x32324d34u;
    OSStart(); app_panic(2);
}
