#ifndef ESC_POWER_H
#define ESC_POWER_H

#include <stdbool.h>
#include <stdint.h>

enum { ESC_VIN_VALID = 1u, ESC_CUR_VOLTAGE_VALID = 2u, ESC_CURRENT_CALIBRATED = 4u };

struct esc_power_sample {
    uint32_t vin_raw, cur_raw, vref_raw;
    uint32_t vdda_mv, vin_prot_mv, cur_pin_mv, current_ma, flags;
};

struct esc_power_sample esc_power_convert(uint16_t vin, uint16_t cur, uint16_t vref,
                                          uint16_t vref_cal, uint32_t zero_mv,
                                          uint32_t uv_per_amp);
bool esc_battery_3s_percent(const struct esc_power_sample *sample, uint8_t *percent);

#endif
