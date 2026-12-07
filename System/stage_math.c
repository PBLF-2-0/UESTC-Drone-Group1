#include "stage_math.h"

static const float pi = 3.14159265358979323846f;
static const float half_pi = 1.57079632679489661923f;

/* All callers use Euler angles in [-pi, pi]. Reflect into [-pi/2, pi/2]. */
float stage_sin(float x)
{
    if (x > half_pi) x = pi - x;
    if (x < -half_pi) x = -pi - x;
    const float u = x*x;
    return x*(1.0f+u*(-1.0f/6.0f+u*(1.0f/120.0f+u*(-1.0f/5040.0f+
           u*(1.0f/362880.0f-u/39916800.0f)))));
}

float stage_cos(float x)
{
    return stage_sin(half_pi - __builtin_fabsf(x));
}

static float atan_unit(float x)
{
    /* Range-reduce around pi/4 to bound the alternating series by |z|<=0.415. */
    const int high = x > 0.41421356237f;
    const float z = high ? (x-1.0f)/(x+1.0f) : x;
    const float u = z*z;
    const float a = z*(1.0f+u*(-1.0f/3.0f+u*(1.0f/5.0f+u*(-1.0f/7.0f+
                    u*(1.0f/9.0f+u*(-1.0f/11.0f+u/13.0f))))));
    return high ? .785398163397f + a : a;
}

float stage_atan2(float y, float x)
{
    const float a = __builtin_fabsf(x), b = __builtin_fabsf(y);
    if (a == 0 && b == 0) return 0;
    float v = a >= b ? atan_unit(b/a) : half_pi - atan_unit(a/b);
    if (x < 0) v = pi - v;
    return y < 0 ? -v : v;
}

float stage_asin(float x)
{
    if (x >= 1) return half_pi;
    if (x <= -1) return -half_pi;
    return stage_atan2(x, stage_sqrt((1.0f-x)*(1.0f+x)));
}
