#ifndef POWER_ADC_H
#define POWER_ADC_H
#include "esc_power.h"

enum { POWER_ADC_CHANNELS=4u, POWER_ADC_HALF_SCANS=42u, /* 7.872 ms at 10.5 MHz */
       POWER_ADC_DMA_VALUES=2u*POWER_ADC_HALF_SCANS*POWER_ADC_CHANNELS };
struct power_adc_snapshot {
    struct esc_power_sample power;
    uint32_t tick,sequence;
    uint16_t light;
};
struct power_adc_diagnostics {
    uint32_t frames,irqs,errors,overruns,restarts,last_flags,last_tick,max_irq_cycles;
    bool running;
};
extern volatile struct power_adc_diagnostics g_power_adc;
extern volatile uint16_t g_power_adc_dma[POWER_ADC_DMA_VALUES];
/* Register before init. Called in IRQ context with one complete scan average,
 * or immediately with flags cleared after an acquisition fault. No blocking. */
void power_adc_set_notify(void (*notify)(const struct esc_power_sample *,uint32_t));
void power_adc_init(void);
void power_adc_snapshot(struct power_adc_snapshot *sample);
/* Task-context bounded recovery only. Healthy acquisition needs no polling. */
void power_adc_service(void);
#endif
