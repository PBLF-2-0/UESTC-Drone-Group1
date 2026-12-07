#ifndef ATTITUDE_IRQ_H
#define ATTITUDE_IRQ_H
#include <stdbool.h>
#include <stdint.h>
enum { ATTITUDE_IMU_EDGE = 1, ATTITUDE_MAG_EDGE = 2 };
struct attitude_irq_stats { uint32_t imu, mag; };
extern volatile struct attitude_irq_stats g_attitude_irq;
void attitude_irq_init(void (*notify)(void));
void attitude_irq_configure(unsigned device, bool enabled, bool rising);
uint8_t attitude_irq_take(void);
/* DWT cycle count and OS tick taken in the IMU data-ready interrupt of the
 * latest edge: the sample instant, free of the read time and of preemption.
 * False before the first edge. */
bool attitude_irq_imu_stamp(uint32_t *cycles, uint32_t *tick);
#endif
