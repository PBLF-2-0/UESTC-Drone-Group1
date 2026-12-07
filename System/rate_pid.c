#include "pid_trial.h"

static float filter_hz = 15.f;
static float output_limit = .25f;
static float integral_limit = .15f;

void rate_pid_configure(float hz, float output, float integral)
{
    if (hz >= 1.f && hz <= 200.f) filter_hz = hz;
    if (output > 0.f && output <= .5f) output_limit = output;
    if (integral >= 0.f && integral <= .5f) integral_limit = integral;
}

void rate_pid_mix(const int16_t correction[3], int16_t motors[4])
{
    /* X forward, Y left, Z up. Pitch positive nose-up, yaw positive right.
       M1 rear-left CCW, M2 front-left CW, M3 rear-right CW, M4 front-right CCW. */
    const int roll = correction[0], pitch = correction[1], yaw = correction[2];
    motors[0] = (int16_t)( roll - pitch + yaw);
    motors[1] = (int16_t)( roll + pitch - yaw);
    motors[2] = (int16_t)(-roll - pitch - yaw);
    motors[3] = (int16_t)(-roll + pitch + yaw);
}

static float clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

bool rate_pid_update(struct rate_pid *state, float target, float rate, float dt,
                     struct rate_pid_result *result)
{
    *result = (struct rate_pid_result){0};
    if (!(dt >= .002f && dt <= .060f && rate >= -10.0f && rate <= 10.0f &&
          target >= -1.0f && target <= 1.0f)) {
        state->integral = state->derivative = 0;
        state->has_previous = false;
        return false;
    }

    const float error = target - rate;
    result->p = state->gains.kp * error;
    if (state->has_previous) {
        const float change = (rate - state->previous_rate) / dt;
        const float weight = dt / (dt + 1.0f / (6.2831853f * filter_hz));
        state->derivative += weight * (change - state->derivative);
    }
    state->previous_rate = rate;
    state->has_previous = true;
    result->d = -state->gains.kd * state->derivative;
    const float step = state->gains.ki * error * dt;
    const float candidate = clamp(state->integral + step, integral_limit);
    const float requested = result->p + candidate + result->d;
    if (!((requested > output_limit && step > 0) || (requested < -output_limit && step < 0)))
        state->integral = candidate;
    result->i = state->integral;
    const float sum = result->p + result->i + result->d;
    result->output = clamp(sum, output_limit);
    result->limited = sum != result->output;
    return true;
}
