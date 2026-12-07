#include "esc_power.h"

enum { ADC_FULL_SCALE = 4095u, FACTORY_VDDA_MV = 3300u };

struct esc_power_sample esc_power_convert(uint16_t vin, uint16_t cur, uint16_t vref,
                                          uint16_t vref_cal, uint32_t zero_mv,
                                          uint32_t uv_per_amp)
{
    struct esc_power_sample sample = { .vin_raw = vin, .cur_raw = cur, .vref_raw = vref };
    if (!vref || vref > ADC_FULL_SCALE || !vref_cal || vref_cal > ADC_FULL_SCALE) return sample;
    const uint32_t vdda = (FACTORY_VDDA_MV * vref_cal + vref / 2u) / vref;
    if (vdda < 1800u || vdda > 3600u) return sample;
    sample.vdda_mv = vdda;

    if (vin < ADC_FULL_SCALE) {
        sample.vin_prot_mv = (vin * vdda * 16u + ADC_FULL_SCALE / 2u) / ADC_FULL_SCALE;
        sample.flags |= ESC_VIN_VALID;
    }
    if (cur < ADC_FULL_SCALE) {
        const uint32_t divisor = ADC_FULL_SCALE * 18u;
        sample.cur_pin_mv = (cur * vdda * 28u + divisor / 2u) / divisor;
        sample.flags |= ESC_CUR_VOLTAGE_VALID;
        if (uv_per_amp && zero_mv <= 5000u) {
            const uint32_t delta = sample.cur_pin_mv > zero_mv ? sample.cur_pin_mv - zero_mv : 0u;
            const uint64_t current = ((uint64_t)delta * 1000000u + uv_per_amp / 2u) / uv_per_amp;
            if (current <= UINT32_MAX) {
                sample.current_ma = (uint32_t)current;
                sample.flags |= ESC_CURRENT_CALIBRATED;
            }
        }
    }
    return sample;
}

bool esc_battery_3s_percent(const struct esc_power_sample *sample, uint8_t *percent)
{
    /* Rounded points from EdgeTX BattAnalog's LiPo curve. VIN_PROT is
     * measured after D1, so the result is an estimate for this bench pack. */
    static const struct {
        uint16_t cell_mv;
        uint8_t percent;
    } curve[] = {
        {3300, 0}, {3680, 10}, {3740, 20}, {3790, 30}, {3820, 40},
        {3850, 50}, {3900, 60}, {3960, 70}, {4020, 80}, {4110, 90}, {4200, 100}
    };
    const uint32_t pack_mv = sample->vin_prot_mv;
    /* A USB-powered bench assembly can still show roughly 5 V after the
     * drive battery is removed. Only estimate across the 3S display range. */
    if (!(sample->flags & ESC_VIN_VALID) || pack_mv < 8000u || pack_mv > 12750u) return false;

    if (pack_mv <= 3u * curve[0].cell_mv) {
        *percent = 0u;
        return true;
    }
    for (unsigned i = 1; i < sizeof curve / sizeof curve[0]; ++i) {
        const uint32_t high_mv = 3u * curve[i].cell_mv;
        if (pack_mv <= high_mv) {
            const uint32_t low_mv = 3u * curve[i - 1u].cell_mv;
            const uint32_t span = high_mv - low_mv;
            const uint32_t rise = curve[i].percent - curve[i - 1u].percent;
            *percent = (uint8_t)(curve[i - 1u].percent +
                                ((pack_mv - low_mv) * rise + span / 2u) / span);
            return true;
        }
    }
    *percent = 100u;
    return true;
}
