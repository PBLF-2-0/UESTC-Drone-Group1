#ifndef INTEGRATION_H
#define INTEGRATION_H
#include "attitude.h"
#include "gy86.h"
#include "rc_input.h"
#include "serial.h"
enum { SENSOR_MPU=1u, SENSOR_MAG=2u, SENSOR_BARO=4u, SENSOR_ALL=7u };
struct sensor_snapshot {
    GY86_Data data;
    uint32_t sequence, tick, ready_mask, valid_mask;
    uint32_t errors[3], good_tick[3], last_error[3];
    struct attitude_sample attitude;
};
struct integration_diagnostics {
    uint32_t sensor_cycles, telemetry_cycles, rc_cycles;
    uint32_t rx_commands, telemetry_dropped, external_keys;
    /* Free stack words (OSTaskStkChk) of priorities 5..13 (Input, RemoteMotor,
     * GY86, SBUS, Bluetooth, MTF02P, BoardBench, OLED, Flash; 0 a task not
     * built) and [9] the idle task, refreshed with the 1 Hz U line. */
    uint32_t stack_free[10];
    struct serial_stats uart;
};
extern volatile struct sensor_snapshot g_sensor;
extern volatile struct rc_snapshot g_rc;
extern volatile struct integration_diagnostics g_integration;
#endif
