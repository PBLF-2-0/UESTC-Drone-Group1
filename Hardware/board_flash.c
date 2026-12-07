#include "board_flash.h"
#include "board_settings.h"
#include "flash_log.h"
#include "flight_recorder.h"
#include "stage_event_log.h"
#include "pid_archive.h"
#include "pid_trial.h"
#include "serial.h"
#include "telemetry.h"
#include "ucos_ii.h"
#include "w25q128.h"

enum {
    /* Priority 10: below control, sensor, receiver and flow tasks, above
     * telemetry, board peripherals and OLED refresh. */
    FLASH_TASK_PRIO = BOARD_FLASH_PRIO, FLASH_STACK_WORDS = 768u, FLASH_POLL_MS = 50u,
    LOG_PERIOD_MS = 5000u, LOG_DUMP_SPACING_MS = 300u
};
_Static_assert(OS_MAX_TASKS >= 9u, "Integrated profile requires a TCB for board Flash");
static const uint32_t test_sector = W25Q128_SIZE - W25Q128_SECTOR_SIZE;
static OS_STK stack[FLASH_STACK_WORDS] __attribute__((aligned(8)));
volatile struct board_flash_observation g_board_flash;
volatile bool g_pid_archive_ready;
static struct stage_event_queue stage_queue;
static uint32_t stage_write_failures;

/* Settings hand-off between the motor task (owner of the live values) and
 * this task (sole user of the SPI Flash). keep.payload carries the boot copy
 * once before keep.boot_ready is published, then runtime save requests. */
static struct {
    uint8_t payload[SETTINGS_PAYLOAD];
    uint32_t boot_sequence, request, done, sequence;
    uint16_t result;
    uint8_t source;
    bool boot_ready;
} keep;

bool board_flash_settings_boot(struct board_settings *settings, uint8_t *source, uint32_t *sequence)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const bool ready = keep.boot_ready;
    const uint8_t src = keep.source;
    const uint32_t seq = keep.boot_sequence;
    OS_EXIT_CRITICAL();
    if (!ready) return false;
    /* Before motor_task calls board_flash_settings_request(), keep.payload
     * holds the immutable boot payload read by flash_task. */
    if (src == SETTINGS_STORED && board_settings_unpack(keep.payload, settings)) {
        *source = SETTINGS_STORED;
        *sequence = seq;
        return true;
    }
    board_settings_defaults(settings);
    *source = src == SETTINGS_STORED ? SETTINGS_REJECTED : src;
    *sequence = src == SETTINGS_STORED ? seq : 0u;
    return true;
}

void board_flash_settings_request(const uint8_t *payload, uint32_t generation)
{
    /* Copy payload outside the critical section to keep interrupt latency
     * bounded; motor_task only submits after the previous save completes,
     * and the critical section publishes the generation afterwards. */
    for (unsigned i = 0; i < SETTINGS_PAYLOAD; ++i) keep.payload[i] = payload[i];
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    keep.request = generation;
    OS_EXIT_CRITICAL();
}

bool board_flash_settings_done(uint32_t generation, uint16_t *result, uint32_t *sequence)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const bool done = keep.done == generation;
    if (done) { *result = keep.result; *sequence = keep.sequence; }
    OS_EXIT_CRITICAL();
    return done;
}

static void service_settings(bool flash_ok)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    const uint32_t generation = keep.request;
    const bool due = generation != keep.done;
    OS_EXIT_CRITICAL();
    if (!due) return;
    /* The motor task does not request again before this one is done, so
     * the hand-off copy stays unchanged while it is written. */
    uint32_t sequence = 0;
    const enum flash_result result = flash_ok ? board_settings_save(keep.payload, &sequence) : FLASH_NOT_READY;
    OS_ENTER_CRITICAL();
    keep.result = (uint16_t)result;
    keep.sequence = sequence;
    keep.done = generation;
    OS_EXIT_CRITICAL();
}

void board_flash_stage_event(const struct stage_log_event *event)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    stage_event_push(&stage_queue,*event);
    OS_EXIT_CRITICAL();
}

static enum flash_result blank_test_sector(void)
{
    uint8_t data[128];
    for (unsigned offset = 0; offset < W25Q128_SECTOR_SIZE; offset += sizeof data) {
        const enum flash_result result = w25q128_read(test_sector + offset, data, sizeof data);
        if (result != FLASH_OK) return result;
        for (unsigned i = 0; i < sizeof data; ++i) {
            if (data[i] != 0xffu) return FLASH_TEST_NOT_EMPTY;
        }
        OSTimeDly(1u);
    }
    return FLASH_OK;
}

static enum flash_result test_write(void)
{
    enum flash_result result = blank_test_sector();
    if (result != FLASH_OK) return result;

    uint8_t pattern[W25Q128_PAGE_SIZE];
    for (unsigned i = 0; i < sizeof pattern; ++i) pattern[i] = (uint8_t)(0xa5u ^ i);
    result = w25q128_program_page(test_sector, pattern, sizeof pattern);
    if (result == FLASH_OK)
        result = w25q128_program_page(test_sector + W25Q128_PAGE_SIZE, pattern, 16u);

    enum flash_result restored = w25q128_erase_sector(test_sector);
    if (restored == FLASH_OK) restored = blank_test_sector();
    g_board_flash.restore_result = restored;
    return result == FLASH_OK ? restored : result;
}

static void log_append(struct flash_log_record *record, enum log_kind kind)
{
    record->kind = kind;
    g_board_flash.log_result = flash_log_append(record);
    if (g_board_flash.log_result == FLASH_OK) {
        ++g_board_flash.log_writes;
        g_board_flash.log_sequence = record->sequence;
    }
}

/* At most one event write per service pass. Retry a transient SPI failure
 * off the motor task; reserve bandwidth for the existing PID archive. */
static void write_stage_event(uint32_t now)
{
    static struct stage_log_event event;
    static unsigned attempts;
    static uint32_t retry_ms;
    OS_CPU_SR cpu_sr;
    if (attempts && (int32_t)(now-retry_ms)<0) return;
    OS_ENTER_CRITICAL();
    const bool pending=attempts || stage_event_pop(&stage_queue,&event);
    const uint32_t drops=stage_queue.dropped+stage_write_failures;
    OS_EXIT_CRITICAL();
    if (!pending) return;
    struct flash_log_record record=stage_event_record(&event,drops);
    log_append(&record,LOG_STAGE);
    if (g_board_flash.log_result==FLASH_OK) attempts=0;
    else if (++attempts>=3u) { ++stage_write_failures; attempts=0; }
    else retry_ms=now+250u;
}

static void format_record(struct text_buffer *text, const struct flash_log_record *record)
{
    const uint32_t fields[] = {
        record->sequence, record->kind, record->uptime_ms, record->reset_flags, record->panic_code,
        record->cfsr, record->hfsr, record->input_count, record->motor_count, record->oled_count,
        record->motor_mask, record->dshot_errors, record->vdda_mv, record->vin_mv
    };
    text_append(text, "D");
    for (unsigned i = 0; i < sizeof fields / sizeof fields[0]; ++i) {
        text_append(text, ",");
        text_u32(text, fields[i]);
    }
    text_append(text, "\r\n");
}

/* One line per due poll. The same task keeps recording between export rows. */
static void poll_export(uint32_t now)
{
    static enum { IDLE, HEADER, RECORD, END } stage;
    static struct flash_log_ref snapshot[FLASH_LOG_RECENT];
    static unsigned remaining, retries;
    static uint32_t due;
    static enum flash_result result;
    if (stage == IDLE) {
        if (!g_board_flash.log_request) return;
        g_board_flash.log_request = 0u;
        remaining = flash_log_export(snapshot);
        result = g_board_flash.log_ready ? FLASH_OK : g_board_flash.log_result;
        retries = 0u;
        stage = HEADER;
    } else if ((int32_t)(now - due) < 0) return;

    char line[176];
    struct text_buffer text = {line, sizeof line, 0};
    if (stage == HEADER) {
        text_append(&text, "D,seq,type,ms,reset,panic,cfsr,hfsr,input,motor,oled,mask,dshot_err,vdda_mV,vin_mV\r\n");
    } else if (stage == RECORD) {
        struct flash_log_record record;
        result = flash_log_read_ref(snapshot[remaining - 1u], &record);
        if (result == FLASH_OK) format_record(&text, &record);
        else stage = END;
    }
    if (stage == END) {
        text_append(&text, "D,end,");
        text_u32(&text, result);
        text_append(&text, "\r\n");
    }
    if (!serial_write(1u, line, text.length)) {
        due = now + 100u;
        if (++retries >= 3u) {
            stage = stage == RECORD ? END : IDLE;
            result = FLASH_IN_USE;
            retries = 0u;
        }
        return;
    }
    retries = 0u;
    due = now + LOG_DUMP_SPACING_MS;
    if (stage == END) stage = IDLE;
    else {
        if (stage == RECORD) --remaining;
        stage = remaining && result == FLASH_OK ? RECORD : END;
    }
}

static void flash_task(void *arg)
{
    (void)arg;
    OSTimeDly(10u); /* Let the flash finish its power-up write inhibition window. */
    uint32_t id = 0;
    const enum flash_result probe = w25q128_probe(&id);
    g_board_flash.jedec_id = id;
    g_board_flash.probe_result = probe;
    uint8_t first[4] = {0};
    g_board_flash.read_result = probe == FLASH_OK ? w25q128_read(0u, first, sizeof first) : probe;
    g_board_flash.first_word = (uint32_t)first[0] | ((uint32_t)first[1] << 8) |
                               ((uint32_t)first[2] << 16) | ((uint32_t)first[3] << 24);
    g_board_flash.probe_done = 1u;

    uint32_t boot_sequence = 0;
    enum settings_source source = SETTINGS_NO_FLASH;
    if (probe == FLASH_OK) {
        const int found = board_settings_read_newest(keep.payload, &boot_sequence);
        source = found < 0 ? SETTINGS_NO_FLASH : found ? SETTINGS_STORED : SETTINGS_DEFAULTS;
    }
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    keep.boot_sequence = boot_sequence; keep.source = (uint8_t)source;
    keep.boot_ready = true;
    OS_EXIT_CRITICAL();

    g_board_flash.log_result = probe == FLASH_OK ? flash_log_open() : probe;
    g_board_flash.log_ready = g_board_flash.log_result == FLASH_OK;
    const enum flash_result archive = probe == FLASH_OK ? pid_archive_open() : probe;
    g_pid_archive_ready = archive == FLASH_OK;
    if (probe == FLASH_OK) flight_rec_open(); else flight_rec_absent();
    struct flash_log_record record = {0};
    board_flash_snapshot(&record);
    uint32_t last_motor = record.motor_mask;
    uint32_t next_sample = record.uptime_ms + 1000u;
    if (g_board_flash.log_ready) log_append(&record, LOG_BOOT);

    for (;;) {
        /* Flight records first: the ring holds about 0.6 s of rows. The PID bench
         * ring holds 0.5 s; both are drained every 5 ms while they are in use. */
        const bool recorder_busy = probe == FLASH_OK && flight_rec_service(OSTimeGet());
        const bool bench_busy = pid_trial_flash_service(archive);
        service_settings(probe == FLASH_OK);
        if (g_board_flash.log_ready) {
            write_stage_event(OSTimeGet());
            board_flash_snapshot(&record);
            if (last_motor != record.motor_mask) {
                log_append(&record, LOG_MOTOR_CHANGE);
                last_motor = record.motor_mask;
                next_sample = record.uptime_ms + LOG_PERIOD_MS;
            } else if ((int32_t)(record.uptime_ms - next_sample) >= 0) {
                log_append(&record, LOG_HEARTBEAT);
                next_sample = record.uptime_ms + LOG_PERIOD_MS;
            }
        }
        if (g_board_flash.test_request == BOARD_FLASH_TEST_REQUEST) {
            g_board_flash.test_request = 0u;
            g_board_flash.restore_result = FLASH_NOT_READY;
            g_board_flash.test_result = test_write();
            ++g_board_flash.test_runs;
        }
        poll_export(OSTimeGet());
        OSTimeDly(recorder_busy || bench_busy ? 5u : FLASH_POLL_MS);
    }
}

void board_flash_start(void)
{
    g_board_flash.task_error = OSTaskCreateExt(flash_task, 0, &stack[FLASH_STACK_WORDS - 1u],
        FLASH_TASK_PRIO, FLASH_TASK_PRIO, stack, FLASH_STACK_WORDS, 0,
        OS_TASK_OPT_STK_CHK | OS_TASK_OPT_STK_CLR);
}
