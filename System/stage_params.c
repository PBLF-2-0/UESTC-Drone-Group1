#include "stage_params.h"
#include "pid_trial.h"

#define STAGE_PARAM_INFO(id, name, def, lo, hi) [id] = {def, lo, hi},
const struct stage_param_info stage_param_info[STAGE_PARAM_COUNT] = { STAGE_PARAMS(STAGE_PARAM_INFO) };
#undef STAGE_PARAM_INFO
#define STAGE_PARAM_DEFAULT(id, name, def, lo, hi) [id] = def,
int16_t g_stage_param[STAGE_PARAM_COUNT] = { STAGE_PARAMS(STAGE_PARAM_DEFAULT) };
#undef STAGE_PARAM_DEFAULT

bool stage_param_valid(unsigned id, int32_t value)
{
    if (id >= STAGE_PARAM_COUNT) return false;
    const struct stage_param_info *p = &stage_param_info[id];
    if (value < p->min || value > p->max) return false;
    /* An automatic landing threshold is either off or a plausible cell voltage. */
    if (id == PARAM_BATTERY_LAND_CELL && value && value < 2500) return false;
    if (id == PARAM_BATTERY_ARM_CELL && value && value < 3000) return false;
    if (id == PARAM_HEIGHT_THRUST_MIN && value >= g_stage_param[PARAM_HEIGHT_THRUST_MAX]) return false;
    if (id == PARAM_HEIGHT_THRUST_MAX && value <= g_stage_param[PARAM_HEIGHT_THRUST_MIN]) return false;
    /* The slow part of a receiver-loss descent cannot be faster than the rest. */
    if (id == PARAM_RC_SLOW && value > g_stage_param[PARAM_RC_DESCENT]) return false;
    if (id == PARAM_RC_DESCENT && value < g_stage_param[PARAM_RC_SLOW]) return false;
    if (id == PARAM_FLOW_QUALITY_RESUME && value < g_stage_param[PARAM_FLOW_QUALITY_MIN]) return false;
    if (id == PARAM_FLOW_QUALITY_MIN && value > g_stage_param[PARAM_FLOW_QUALITY_RESUME]) return false;
    /* The height knob and the mode switch need channels of their own. */
    if (id == PARAM_HEIGHT_KNOB_CH && value && value == g_stage_param[PARAM_MODE_SWITCH_CH]) return false;
    if (id == PARAM_MODE_SWITCH_CH && value && value == g_stage_param[PARAM_HEIGHT_KNOB_CH]) return false;
    /* Low and high bands of the two-height flow calibration stay at least 150 mm apart. */
    if (id == PARAM_FLOW_CAL_LOW_MM && value + 150 > g_stage_param[PARAM_FLOW_CAL_HIGH_MM]) return false;
    if (id == PARAM_FLOW_CAL_HIGH_MM && value - 150 < g_stage_param[PARAM_FLOW_CAL_LOW_MM]) return false;
    /* The link rate is one of the HC-05 rates. */
    if (id == PARAM_LINK_BAUD && value != 96 && value != 192 && value != 384 && value != 576 && value != 1152) return false;
    return true;
}

void stage_params_apply(void)
{
    rate_pid_configure((float)g_stage_param[PARAM_RATE_D_FILTER_HZ],
                       .001f * g_stage_param[PARAM_RATE_OUTPUT_LIMIT],
                       .001f * g_stage_param[PARAM_RATE_I_LIMIT]);
}

bool stage_param_set(unsigned id, int32_t value)
{
    if (!stage_param_valid(id, value)) return false;
    g_stage_param[id] = (int16_t)value;
    if (id == PARAM_RATE_D_FILTER_HZ || id == PARAM_RATE_OUTPUT_LIMIT || id == PARAM_RATE_I_LIMIT)
        stage_params_apply();
    return true;
}

void stage_params_defaults(void)
{
    for (unsigned i = 0; i < STAGE_PARAM_COUNT; ++i) g_stage_param[i] = stage_param_info[i].def;
    stage_params_apply();
}
