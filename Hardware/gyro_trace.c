#include "gyro_trace.h"
#include "gy86.h"
#include "i2c.h"
#include "board.h"
#include "ucos_ii.h"
#include "imu_rate.h"

enum { SAMPLE_DIV = 0x19, CONFIG = 0x1a, FIFO_EN = 0x23, USER_CTRL = 0x6a,
       FIFO_COUNT = 0x72, FIFO_DATA = 0x74 };
struct gyro_trace_record g_gyro_trace_record;
int16_t g_gyro_trace_samples[GYRO_TRACE_SAMPLES];
static volatile enum gyro_trace_state state;
static volatile bool cancelled;
static bool configured, restore_failed;
static uint32_t due, first_cycles;
static uint8_t saved_div, saved_fifo, saved_control, saved_config;

bool gyro_trace_busy(void) { return state == GYRO_TRACE_WAIT || state == GYRO_TRACE_ACTIVE; }
bool gyro_trace_restore_failed(void) { bool failed = restore_failed; restore_failed = false; return failed; }

void gyro_trace_request(unsigned axis, uint32_t start_at_ms, bool wideband)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL();
    if (!gyro_trace_busy() && axis < 3u) {
        g_gyro_trace_record = (struct gyro_trace_record){.magic = GYRO_TRACE_MAGIC_FS2000, .axis = (uint8_t)axis,
            .hz = GYRO_TRACE_HZ, .bandwidth_hz = wideband ? 256u : 42u};
        due = start_at_ms;
        cancelled = false;
        configured = restore_failed = false;
        __sync_synchronize();
        state = GYRO_TRACE_WAIT;
    }
    OS_EXIT_CRITICAL();
}

void gyro_trace_cancel(void) { cancelled = true; }

static bool write_checked(uint8_t reg, uint8_t value)
{
    uint8_t actual;
    return !I2C_WriteByte(MPU6050_ADDRESS, reg, value) &&
           !I2C_ReadByte(MPU6050_ADDRESS, reg, &actual) && actual == value;
}

static void finish(enum gyro_trace_state result, uint32_t cycles)
{
    if (configured) {
        /* Do all restoration writes even if an earlier transaction failed. */
        bool ok = I2C_WriteByte(MPU6050_ADDRESS, FIFO_EN, 0) == 0;
        ok = write_checked(SAMPLE_DIV, saved_div) && ok;
        ok = write_checked(CONFIG, saved_config) && ok;
        ok = write_checked(USER_CTRL, saved_control) && ok;
        ok = write_checked(FIFO_EN, saved_fifo) && ok;
        configured = false;
        if (!ok) { result = GYRO_TRACE_RESTORE; restore_failed = true; }
        g_gyro_trace_record.span_us = (cycles - first_cycles) / (BOARD_CPU_HZ / 1000000u);
    }
    g_gyro_trace_record.state = (uint8_t)result;
    __sync_synchronize();
    state = result;
}

bool gyro_trace_service(uint32_t now_ms, uint32_t cycles)
{
    if (state == GYRO_TRACE_WAIT) {
        if (cancelled) { finish(GYRO_TRACE_STOPPED, cycles); return false; }
        if ((int32_t)(now_ms - due) < 0) return false;
        uint8_t config;
        if (I2C_ReadByte(MPU6050_ADDRESS, CONFIG, &config) ||
            I2C_ReadByte(MPU6050_ADDRESS, SAMPLE_DIV, &saved_div) ||
            I2C_ReadByte(MPU6050_ADDRESS, FIFO_EN, &saved_fifo) ||
            I2C_ReadByte(MPU6050_ADDRESS, USER_CTRL, &saved_control)) {
            finish(GYRO_TRACE_IO, cycles); return false;
        }
        /* DLPF=3 uses 1 kHz / (0+1). Explicit wideband uses DLPF=0 and
         * 8 kHz / (7+1). Reject another FIFO owner or an unknown baseline;
         * the control baseline divider follows imu_rate.h. */
        if ((config & 7u) != 3u || saved_div != IMU_SAMPLE_DIV || saved_fifo || saved_control) {
            finish(GYRO_TRACE_CONFIG, cycles); return false;
        }
        configured = true;
        saved_config = config;
        first_cycles = cycles;
        g_gyro_trace_record.start_ms = now_ms;
        if (I2C_WriteByte(MPU6050_ADDRESS, FIFO_EN, 0) ||
            !write_checked(CONFIG,(uint8_t)((config & ~7u) | (g_gyro_trace_record.bandwidth_hz==256u ? 0u : 3u))) ||
            !write_checked(SAMPLE_DIV,g_gyro_trace_record.bandwidth_hz==256u ? 7u : 0u) ||
            I2C_WriteByte(MPU6050_ADDRESS, USER_CTRL, 4u) ||
            !write_checked(USER_CTRL, 64u) ||
            !write_checked(FIFO_EN, (uint8_t)(64u >> g_gyro_trace_record.axis))) {
            finish(GYRO_TRACE_IO, cycles); return false;
        }
        g_gyro_trace_record.state = GYRO_TRACE_ACTIVE;
        __sync_synchronize();
        state = GYRO_TRACE_ACTIVE;
        return true;
    }
    if (state != GYRO_TRACE_ACTIVE) return false;
    uint8_t count_bytes[2];
    if (I2C_ReadData(MPU6050_ADDRESS, FIFO_COUNT, count_bytes, sizeof count_bytes)) {
        finish(GYRO_TRACE_IO, cycles); return false;
    }
    const unsigned available = ((unsigned)count_bytes[0] << 8) | count_bytes[1];
    if (available >= 1024u) { finish(GYRO_TRACE_OVERFLOW, cycles); return false; }
    /* A backlog is bounded. Never monopolize the bus while draining a late FIFO. */
    unsigned bytes = available & ~1u;
    if (bytes > 96u) bytes = 96u;
    while (bytes && g_gyro_trace_record.count < GYRO_TRACE_SAMPLES) {
        uint8_t data[30];
        unsigned length = bytes < sizeof data ? bytes : sizeof data;
        const unsigned remaining = (GYRO_TRACE_SAMPLES - g_gyro_trace_record.count) * 2u;
        if (length > remaining) length = remaining;
        if (I2C_ReadData(MPU6050_ADDRESS, FIFO_DATA, data, (uint8_t)length)) {
            finish(GYRO_TRACE_IO, cycles); return false;
        }
        for (unsigned i = 0; i < length; i += 2u)
            g_gyro_trace_samples[g_gyro_trace_record.count++] = (int16_t)((uint16_t)data[i] << 8 | data[i + 1u]);
        bytes -= length;
    }
    if (g_gyro_trace_record.count == GYRO_TRACE_SAMPLES) finish(GYRO_TRACE_COMPLETE, cycles);
    else if (cancelled) finish(GYRO_TRACE_STOPPED, cycles);
    else if (now_ms - g_gyro_trace_record.start_ms > 2400u) finish(GYRO_TRACE_TIMEOUT, cycles);
    return state == GYRO_TRACE_ACTIVE;
}
