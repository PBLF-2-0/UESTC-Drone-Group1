#ifndef STAGE_MATH_H
#define STAGE_MATH_H
/* Trigonometry for bounded rotation angles, in radians. Freestanding Cortex-M4F. */
float stage_sin(float radians);
float stage_cos(float radians);
float stage_atan2(float y, float x);
float stage_asin(float x);
static inline float stage_sqrt(float x) { return __builtin_sqrtf(x); }
#endif
