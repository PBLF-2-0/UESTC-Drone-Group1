#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H
#include <stdbool.h>
#include <stdint.h>
/* Report I section 3.1.2.4 measured 1200 us with the same motor family.
 * The new ESC still requires a separate physical spin/stop acceptance test. */
enum { MOTOR_MIN_US = 1000, MOTOR_TEST_US = 1200,
       MOTOR_ARM_MS = 5000, MOTOR_MAX_RUN_MS = 3000 };
enum motor_phase { MOTOR_ARMING, MOTOR_WAIT_RELEASE, MOTOR_READY, MOTOR_RUNNING };
struct motor_control { enum motor_phase phase; uint32_t since_ms; uint16_t pulse_us; };
void motor_control_init(struct motor_control *m, uint32_t now_ms);
void motor_control_step(struct motor_control *m, uint32_t now_ms, bool pressed);
#endif
