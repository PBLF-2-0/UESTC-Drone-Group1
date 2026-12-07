#include "sensor_cal.h"
#include "stage_math.h"

static const float cos_face = 0.819f;     /* 35 degrees: a pose counts for that face */
static const float cos_distinct = 0.9659f; /* 15 degrees: a new pose, not a repeat */

static float absf(float x) { return x < 0.f ? -x : x; }

void sensor_cal_identity(struct sensor_calibration *c)
{
    *c = (struct sensor_calibration){0};
    for (unsigned i = 0; i < 3u; ++i) c->accel_scale[i] = c->mag_scale[i] = 1.f;
}

bool sensor_cal_accel_plausible(const float bias[3], const float scale[3])
{
    for (unsigned i = 0; i < 3u; ++i)
        if (!(absf(bias[i]) <= .3f) || !(scale[i] >= .85f && scale[i] <= 1.15f)) return false;
    return true;
}

bool sensor_cal_mag_plausible(const float offset[3], const float scale[3])
{
    for (unsigned i = 0; i < 3u; ++i)
        if (!(absf(offset[i]) <= 1500.f) || !(scale[i] >= .5f && scale[i] <= 2.f)) return false;
    return true;
}

void sensor_cal_accel(const struct sensor_calibration *c, const float raw[3], float out[3])
{
    const bool on = (c->flags & SENSOR_CAL_ACCEL) != 0u;
    for (unsigned i = 0; i < 3u; ++i) out[i] = on ? (raw[i] - c->accel_bias[i]) * c->accel_scale[i] : raw[i];
}

void sensor_cal_mag(const struct sensor_calibration *c, const int16_t raw[3], float out[3])
{
    const bool on = (c->flags & SENSOR_CAL_MAG) != 0u;
    for (unsigned i = 0; i < 3u; ++i)
        out[i] = on ? ((float)raw[i] - c->mag_offset[i]) * c->mag_scale[i] : (float)raw[i];
}

/* ------------------------------------------------------------- vibration */

void vib_sample(struct vib_stats *v, const int16_t raw[3], unsigned window, float g_per_count)
{
    bool clipped = false;
    if (!v->n) for (unsigned i = 0; i < 3u; ++i) { v->first[i] = raw[i]; v->sum[i] = 0; v->sum2[i] = 0; }
    for (unsigned i = 0; i < 3u; ++i) {
        const int32_t d = (int32_t)raw[i] - v->first[i];
        v->sum[i] += d;
        v->sum2[i] += (int64_t)d * d;
        if (raw[i] >= VIB_CLIP_RAW || raw[i] <= -VIB_CLIP_RAW) clipped = true;
    }
    if (clipped) ++v->clip;
    if (++v->n < window) return;
    const float to_ms2 = g_per_count * 9.80665f;
    for (unsigned i = 0; i < 3u; ++i) {
        const float mean = (float)v->sum[i] / (float)v->n;
        float var = (float)v->sum2[i] / (float)v->n - mean * mean;
        if (var < 0.f) var = 0.f;
        v->std[i] = stage_sqrt(var) * to_ms2;
    }
    v->ready = true;
    v->n = 0;
}

/* ------------------------------------------------------------- 6x6 solver */

/* Gaussian elimination with partial pivoting; false when singular. */
static bool solve6(float a[6][7], float x[6])
{
    for (unsigned c = 0; c < 6u; ++c) {
        unsigned p = c;
        for (unsigned r = c + 1u; r < 6u; ++r) if (absf(a[r][c]) > absf(a[p][c])) p = r;
        if (!(absf(a[p][c]) > 1e-12f)) return false;
        if (p != c) for (unsigned k = 0; k < 7u; ++k) { const float t = a[c][k]; a[c][k] = a[p][k]; a[p][k] = t; }
        for (unsigned r = c + 1u; r < 6u; ++r) {
            const float f = a[r][c] / a[c][c];
            for (unsigned k = c; k < 7u; ++k) a[r][k] -= f * a[c][k];
        }
    }
    for (int r = 5; r >= 0; --r) {
        float s = a[r][6];
        for (unsigned k = (unsigned)r + 1u; k < 6u; ++k) s -= a[r][k] * x[k];
        x[r] = s / a[r][r];
    }
    return true;
}

/* ------------------------------------------------------------- accelerometer */

void accel_cal_start(struct accel_cal *c)
{
    *c = (struct accel_cal){.state = CAL_STATE_RUNNING};
    for (unsigned i = 0; i < 3u; ++i) c->scale[i] = 1.f;
}

void accel_cal_cancel(struct accel_cal *c) { *c = (struct accel_cal){0}; }

static int face_of(const float g[3])
{
    const float n = stage_sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    if (!(n > .5f)) return -1;
    unsigned axis = 0;
    for (unsigned i = 1; i < 3u; ++i) if (absf(g[i]) > absf(g[axis])) axis = i;
    if (absf(g[axis]) < cos_face * n) return -1;
    return (int)(2u * axis + (g[axis] < 0.f ? 1u : 0u)); /* 0 +X, 1 -X, 2 +Y, 3 -Y, 4 +Z, 5 -Z */
}

static void capture(struct accel_cal *c, const float m[3], const struct cal_still_params *p)
{
    const float n = stage_sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
    if (n < .8f || n > 1.2f) { c->note = CAL_NOTE_GRAVITY; return; } /* not resting in gravity */
    const int face = face_of(m);
    if (face < 0) { c->note = CAL_NOTE_BETWEEN; return; }
    for (unsigned k = 0; k < c->points; ++k) {
        const float *q = c->point[k];
        const float nq = stage_sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
        if ((m[0] * q[0] + m[1] * q[1] + m[2] * q[2]) > cos_distinct * n * nq) { c->note = CAL_NOTE_REPEAT; return; }
    }
    if (c->points >= ACAL_POINTS) { c->note = CAL_NOTE_FULL; return; }
    for (unsigned i = 0; i < 3u; ++i) c->point[c->points][i] = m[i];
    ++c->points;
    c->note = 0;
    c->last_face = (uint8_t)(face + 1);
    c->faces |= (uint8_t)(1u << face);
    if (c->faces == 0x3fu) (void)accel_cal_fit(c, p);
}

void accel_cal_sample(struct accel_cal *c, const float g[3], const float rate[3], uint32_t dt_ms,
                      const struct cal_still_params *p)
{
    if (c->state == CAL_STATE_IDLE) return;
    const int face = face_of(g);
    c->face = (uint8_t)(face < 0 ? 0 : face + 1);
    bool moving = dt_ms > 100u;
    for (unsigned i = 0; i < 3u; ++i) if (absf(rate[i]) > p->rate_max) moving = true;
    if (moving && c->still_ms >= p->still_ms / 3u) c->note = CAL_NOTE_MOVING; /* gave up a third of the way in */
    if (moving || !c->n) {
        c->n = 0; c->still_ms = 0;
        for (unsigned i = 0; i < 3u; ++i) { c->first[i] = g[i]; c->sum[i] = c->sum2[i] = 0.f; }
        c->progress = 0;
        if (moving) return;
    }
    for (unsigned i = 0; i < 3u; ++i) {
        const float d = g[i] - c->first[i];
        c->sum[i] += d; c->sum2[i] += d * d;
    }
    ++c->n;
    c->still_ms += dt_ms;
    const uint32_t percent = p->still_ms ? c->still_ms * 100u / p->still_ms : 100u;
    c->progress = (uint16_t)(percent > 100u ? 100u : percent);
    if (c->still_ms < p->still_ms) return;
    float mean[3];
    bool steady = true;
    for (unsigned i = 0; i < 3u; ++i) {
        const float avg = c->sum[i] / (float)c->n;
        const float var = c->sum2[i] / (float)c->n - avg * avg;
        if (var > p->accel_std_max * p->accel_std_max) steady = false;
        mean[i] = c->first[i] + avg;
    }
    c->n = 0; c->still_ms = 0; c->progress = 0;
    if (steady) capture(c, mean, p); else c->note = CAL_NOTE_NOISY;
}

bool accel_cal_redo(struct accel_cal *c, unsigned face)
{
    if (c->state == CAL_STATE_IDLE || face < 1u || face > ACAL_FACES) return false;
    const uint8_t bit = (uint8_t)(1u << (face - 1u));
    if (!(c->faces & bit)) return true; /* not taken: nothing to redo */
    unsigned kept = 0;
    for (unsigned k = 0; k < c->points; ++k) {
        if (face_of(c->point[k]) == (int)face - 1) continue; /* the face capture() gave it */
        if (kept != k) for (unsigned i = 0; i < 3u; ++i) c->point[kept][i] = c->point[k][i];
        ++kept;
    }
    for (unsigned k = kept; k < c->points; ++k) for (unsigned i = 0; i < 3u; ++i) c->point[k][i] = 0.f;
    c->points = (uint8_t)kept;
    c->faces &= (uint8_t)~bit;
    if (c->last_face == face) c->last_face = 0;
    /* Back to collecting: no fit until the face is taken again. */
    c->state = CAL_STATE_RUNNING;
    c->reason = CAL_REASON_NONE;
    c->residual = 0.f;
    for (unsigned i = 0; i < 3u; ++i) { c->bias[i] = 0.f; c->scale[i] = 1.f; }
    c->n = 0; c->still_ms = 0; c->progress = 0; c->note = 0;
    return true;
}

bool accel_cal_fit(struct accel_cal *c, const struct cal_still_params *p)
{
    float b[3] = {0, 0, 0}, s[3] = {1, 1, 1};
    const unsigned n = c->points;
    bool ok = n >= 6u;
    for (unsigned it = 0; ok && it < 30u; ++it) {
        float a[6][7] = {{0}};
        for (unsigned k = 0; k < n; ++k) {
            float u[3], j[6];
            for (unsigned i = 0; i < 3u; ++i) u[i] = (c->point[k][i] - b[i]) * s[i];
            const float norm = stage_sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
            if (!(norm > 1e-3f)) { ok = false; break; }
            const float r = norm - 1.f;
            for (unsigned i = 0; i < 3u; ++i) {
                j[i] = -s[i] * u[i] / norm;
                j[3u + i] = (c->point[k][i] - b[i]) * u[i] / norm;
            }
            for (unsigned x = 0; x < 6u; ++x) {
                for (unsigned y = 0; y < 6u; ++y) a[x][y] += j[x] * j[y];
                a[x][6] -= j[x] * r;
            }
        }
        if (!ok) break;
        for (unsigned x = 0; x < 6u; ++x) a[x][x] *= 1.f + 1e-6f;
        float d[6];
        if (!solve6(a, d)) { ok = false; break; }
        float step = 0.f;
        for (unsigned i = 0; i < 3u; ++i) {
            b[i] += d[i]; s[i] += d[3u + i];
            step += absf(d[i]) + absf(d[3u + i]);
        }
        if (!(step == step) || absf(b[0]) > 10.f || absf(s[0]) > 10.f) { ok = false; break; }
        if (step < 1e-7f) break;
    }
    float sum = 0.f;
    for (unsigned k = 0; ok && k < n; ++k) {
        float u2 = 0.f;
        for (unsigned i = 0; i < 3u; ++i) { const float u = (c->point[k][i] - b[i]) * s[i]; u2 += u * u; }
        const float r = stage_sqrt(u2) - 1.f;
        sum += r * r;
    }
    c->residual = ok ? stage_sqrt(sum / (float)n) : 0.f;
    for (unsigned i = 0; i < 3u; ++i) { c->bias[i] = b[i]; c->scale[i] = s[i]; }
    c->reason = n < 6u ? CAL_REASON_POINTS : !ok ? CAL_REASON_FIT :
                !sensor_cal_accel_plausible(b, s) ?
                    (absf(b[0]) > .3f || absf(b[1]) > .3f || absf(b[2]) > .3f ? CAL_REASON_BIAS : CAL_REASON_SCALE) :
                c->residual > p->residual_max ? CAL_REASON_RESIDUAL : CAL_REASON_NONE;
    c->state = c->reason ? CAL_STATE_FAILED : CAL_STATE_FITTED;
    return !c->reason;
}

/* ------------------------------------------------------------- magnetometer */

void mag_cal_start(struct mag_cal *c)
{
    *c = (struct mag_cal){.state = CAL_STATE_RUNNING};
    for (unsigned i = 0; i < 3u; ++i) c->scale[i] = 1.f;
}

void mag_cal_cancel(struct mag_cal *c) { *c = (struct mag_cal){0}; }

void mag_cal_sample(struct mag_cal *c, const int16_t raw[3])
{
    /* Also after a fit (MCAL,4 or a refused save): samples keep coming for a
     * later refit; the fit shown (offset, scale, ...) does not change. */
    if (c->state == CAL_STATE_IDLE) return;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!c->any || raw[i] < c->min[i]) c->min[i] = raw[i];
        if (!c->any || raw[i] > c->max[i]) c->max[i] = raw[i];
    }
    c->any = true;
    /* Keep samples at least 15 % of the field apart (30 counts at least). */
    float radius = 0.f;
    for (unsigned i = 0; i < 3u; ++i) radius += .5f * (float)(c->max[i] - c->min[i]);
    radius /= 3.f;
    float gap = .15f * radius;
    if (gap < 30.f) gap = 30.f;
    float nearest = 3.4e38f;
    for (unsigned k = 0; k < c->points; ++k) {
        float d2 = 0.f;
        for (unsigned i = 0; i < 3u; ++i) { const float d = (float)(raw[i] - c->point[k][i]); d2 += d * d; }
        if (d2 < nearest) nearest = d2;
    }
    if (nearest < gap * gap) return;
    unsigned slot = c->points;
    if (slot >= MCAL_POINTS) {
        /* Full: the set stays spread over every direction turned through.
         * The new sample replaces one of the two closest kept samples when it
         * lies farther from all of them than those two lie from each other. */
        if (!(nearest > c->pair_d2)) return;
        slot = c->pair_a;
    } else ++c->points;
    for (unsigned i = 0; i < 3u; ++i) c->point[slot][i] = raw[i];
    if (c->points < 2u) { c->pair_d2 = 3.4e38f; }
    else if (slot + 1u == c->points && c->points < MCAL_POINTS) {
        if (nearest < c->pair_d2) {
            c->pair_d2 = nearest;
            c->pair_a = (uint8_t)slot;
        }
    } else {
        c->pair_d2 = 3.4e38f;
        for (unsigned a = 0; a < c->points; ++a)
            for (unsigned b = a + 1u; b < c->points; ++b) {
                float d2 = 0.f;
                for (unsigned i = 0; i < 3u; ++i) { const float d = (float)(c->point[a][i] - c->point[b][i]); d2 += d * d; }
                if (d2 < c->pair_d2) { c->pair_d2 = d2; c->pair_a = (uint8_t)a; }
            }
    }
    /* Directions covered, against the centre and field of the samples so far. */
    c->covered = 0;
    for (unsigned k = 0; radius > 0.f && k < c->points; ++k)
        for (unsigned i = 0; i < 3u; ++i) {
            const float d = (float)c->point[k][i] - .5f * ((float)c->max[i] + (float)c->min[i]);
            if (d > .5f * radius) c->covered |= (uint8_t)(1u << (2u * i));
            if (d < -.5f * radius) c->covered |= (uint8_t)(2u << (2u * i));
        }
}

bool mag_cal_fit(struct mag_cal *c, const struct cal_still_params *p)
{
    const unsigned n = c->points;
    float centre[3], half[3];
    for (unsigned i = 0; i < 3u; ++i) {
        centre[i] = .5f * ((float)c->max[i] + (float)c->min[i]);
        half[i] = .5f * ((float)c->max[i] - (float)c->min[i]);
        if (half[i] < 1.f) half[i] = 1.f;
    }
    bool ok = n >= 12u;
    float x[6] = {0};
    if (ok) {
        /* A x^2 + B y^2 + C z^2 + D x + E y + F z = 1 in normalised coordinates. */
        float a[6][7] = {{0}};
        for (unsigned k = 0; k < n; ++k) {
            float v[3], f[6];
            for (unsigned i = 0; i < 3u; ++i) v[i] = ((float)c->point[k][i] - centre[i]) / half[i];
            for (unsigned i = 0; i < 3u; ++i) { f[i] = v[i] * v[i]; f[3u + i] = v[i]; }
            for (unsigned r = 0; r < 6u; ++r) {
                for (unsigned q = 0; q < 6u; ++q) a[r][q] += f[r] * f[q];
                a[r][6] += f[r];
            }
        }
        ok = solve6(a, x) && x[0] > 0.f && x[1] > 0.f && x[2] > 0.f;
    }
    float radius[3] = {0, 0, 0}, mean = 0.f;
    if (ok) {
        float g = 1.f, o[3];
        for (unsigned i = 0; i < 3u; ++i) { o[i] = -x[3u + i] / (2.f * x[i]); g += x[i] * o[i] * o[i]; }
        ok = g > 0.f;
        for (unsigned i = 0; ok && i < 3u; ++i) {
            c->offset[i] = centre[i] + half[i] * o[i];
            radius[i] = half[i] * stage_sqrt(g / x[i]);
            mean += radius[i] / 3.f;
        }
    }
    if (ok) {
        for (unsigned i = 0; i < 3u; ++i) c->scale[i] = mean / radius[i];
        c->radius = mean;
        float sum = 0.f;
        for (unsigned k = 0; k < n; ++k) {
            float u2 = 0.f;
            for (unsigned i = 0; i < 3u; ++i) {
                const float u = ((float)c->point[k][i] - c->offset[i]) * c->scale[i];
                u2 += u * u;
            }
            const float r = stage_sqrt(u2) / mean - 1.f;
            sum += r * r;
        }
        c->residual = stage_sqrt(sum / (float)n);
        c->span = 2.f;
        for (unsigned i = 0; i < 3u; ++i) {
            const float span = (float)(c->max[i] - c->min[i]) / (2.f * radius[i]);
            if (span < c->span) c->span = span;
        }
    }
    c->reason = n < 12u ? CAL_REASON_POINTS : !ok ? CAL_REASON_FIT :
                c->span < p->span_min ? CAL_REASON_SPAN :
                !sensor_cal_mag_plausible(c->offset, c->scale) ? CAL_REASON_BIAS :
                c->residual > p->residual_max ? CAL_REASON_RESIDUAL : CAL_REASON_NONE;
    c->state = c->reason ? CAL_STATE_FAILED : CAL_STATE_FITTED;
    return !c->reason;
}

/* ------------------------------------------------------------- level trim */

bool sensor_cal_retrim(const struct sensor_calibration *before, const struct sensor_calibration *after,
                       int16_t trim_cdeg[2], int16_t limit)
{
    /* Gravity direction the old trim stood for, in the old calibrated frame. */
    const float r = trim_cdeg[0] * (.01f * .01745329252f), q = trim_cdeg[1] * (.01f * .01745329252f);
    const float old_cal[3] = {stage_sin(q), stage_sin(r) * stage_cos(q), stage_cos(r) * stage_cos(q)};
    float raw[3], now[3];
    const bool had = (before->flags & SENSOR_CAL_ACCEL) != 0u;
    for (unsigned i = 0; i < 3u; ++i)
        raw[i] = had ? old_cal[i] / before->accel_scale[i] + before->accel_bias[i] : old_cal[i];
    sensor_cal_accel(after, raw, now);
    const float n = stage_sqrt(now[0] * now[0] + now[1] * now[1] + now[2] * now[2]);
    if (!(n > .5f)) return false;
    const float roll = stage_atan2(now[1], now[2]) * 5729.5779513f;
    const float pitch = stage_asin(now[0] / n) * 5729.5779513f;
    if (!(roll >= -limit && roll <= limit && pitch >= -limit && pitch <= limit)) return false;
    trim_cdeg[0] = (int16_t)(roll + (roll < 0.f ? -.5f : .5f));
    trim_cdeg[1] = (int16_t)(pitch + (pitch < 0.f ? -.5f : .5f));
    return true;
}

/* ------------------------------------------------------------- link requests */

static int32_t micro(float x) { const float v = x * 1e6f; return (int32_t)(v + (v < 0.f ? -.5f : .5f)); }
static int32_t round_i(float x) { return (int32_t)(x + (x < 0.f ? -.5f : .5f)); }

unsigned sensor_cal_request(struct cal_session *s, bool mag, unsigned n, const int32_t *arg, bool locked,
                            const struct cal_still_params *p, int32_t *v, unsigned *count, int *failure)
{
    s->changed = false;
    const bool well_formed = n == 0u ||
        (n == 1u && arg[0] >= 0 && arg[0] <= (mag ? 4 : 3)) ||                   /* MCAL,4: fit only */
        (n == 2u && !mag && arg[0] == 4 && arg[1] >= 1 && arg[1] <= ACAL_FACES) || /* ACAL,4,face */
        (n == 8u && arg[0] == 5);                                                /* write an archived calibration */
    if (!well_formed) return 1u;
    if (n && arg[0] != 0 && locked) return 3u; /* cancel is always allowed */
    if (n) {
        switch (arg[0]) {
        case 0:
            if (mag) mag_cal_cancel(&s->mag); else accel_cal_cancel(&s->accel);
            break;
        case 1:
            if (!(mag ? s->mag_ok : s->accel_ok)) { *failure = CAL_REASON_SENSOR; return 2u; }
            if (mag) mag_cal_start(&s->mag); else accel_cal_start(&s->accel);
            break;
        case 4:
            if (mag) {
                /* Fit what has been collected, keep collecting, save nothing. */
                if (s->mag.state == CAL_STATE_IDLE) { *failure = CAL_REASON_POINTS; return 2u; }
                (void)mag_cal_fit(&s->mag, p);
            } else if (!accel_cal_redo(&s->accel, (unsigned)arg[1])) {
                *failure = CAL_REASON_POINTS; /* no session */
                return 2u;
            }
            break;
        case 2:
            /* MCAL: a passing fit already shown (MCAL,4) is saved as shown;
             * otherwise everything collected is fitted first. */
            if (mag && s->mag.state != CAL_STATE_IDLE && s->mag.state != CAL_STATE_FITTED)
                (void)mag_cal_fit(&s->mag, p);
            if (mag ? s->mag.state != CAL_STATE_FITTED : s->accel.state != CAL_STATE_FITTED) {
                *failure = mag ? (s->mag.reason ? s->mag.reason : CAL_REASON_POINTS) :
                                 (s->accel.reason ? s->accel.reason : CAL_REASON_POINTS);
                return 2u;
            }
            s->before = s->stored;
            if (mag) {
                for (unsigned i = 0; i < 3u; ++i) { s->stored.mag_offset[i] = s->mag.offset[i]; s->stored.mag_scale[i] = s->mag.scale[i]; }
                const float r = s->mag.residual * 10000.f;
                s->stored.mag_residual = (uint16_t)(r > 65535.f ? 65535.f : r);
                s->stored.flags |= SENSOR_CAL_MAG;
                s->mag.state = CAL_STATE_IDLE;
            } else {
                for (unsigned i = 0; i < 3u; ++i) { s->stored.accel_bias[i] = s->accel.bias[i]; s->stored.accel_scale[i] = s->accel.scale[i]; }
                const float r = s->accel.residual * 1e6f;
                s->stored.accel_residual = (uint16_t)(r > 65535.f ? 65535.f : r);
                s->stored.flags |= SENSOR_CAL_ACCEL;
                s->accel.state = CAL_STATE_IDLE;
            }
            s->changed = true;
            break;
        case 5: {
            /* An earlier calibration from the station's archive, restored as it
             * was saved: ACAL bias 10 ug and scale ppm, MCAL offset 0.1 count and
             * scale ppm, then the residual (ACAL ug, MCAL 0.1 permille). Only a
             * plausible set is taken (the same bounds as a stored copy). */
            float a[3], b[3];
            for (unsigned i = 0; i < 3u; ++i) {
                a[i] = mag ? .1f * (float)arg[1u + i] : 1e-5f * (float)arg[1u + i];
                b[i] = 1e-6f * (float)arg[4u + i];
            }
            if (arg[7] < 0 || arg[7] > 65535 || !(mag ? sensor_cal_mag_plausible(a, b) : sensor_cal_accel_plausible(a, b))) {
                *failure = CAL_REASON_RESIDUAL;
                return 2u;
            }
            s->before = s->stored;
            for (unsigned i = 0; i < 3u; ++i) {
                if (mag) { s->stored.mag_offset[i] = a[i]; s->stored.mag_scale[i] = b[i]; }
                else { s->stored.accel_bias[i] = a[i]; s->stored.accel_scale[i] = b[i]; }
            }
            if (mag) { s->stored.mag_residual = (uint16_t)arg[7]; s->stored.flags |= SENSOR_CAL_MAG; }
            else { s->stored.accel_residual = (uint16_t)arg[7]; s->stored.flags |= SENSOR_CAL_ACCEL; }
            s->changed = true;
            break;
        }
        default: /* 3: remove the stored calibration */
            s->before = s->stored;
            if (mag) {
                s->stored.flags &= (uint8_t)~SENSOR_CAL_MAG;
                for (unsigned i = 0; i < 3u; ++i) { s->stored.mag_offset[i] = 0.f; s->stored.mag_scale[i] = 1.f; }
                s->stored.mag_residual = 0;
            } else {
                s->stored.flags &= (uint8_t)~SENSOR_CAL_ACCEL;
                for (unsigned i = 0; i < 3u; ++i) { s->stored.accel_bias[i] = 0.f; s->stored.accel_scale[i] = 1.f; }
                s->stored.accel_residual = 0;
            }
            s->changed = true;
            break;
        }
    }
    if (mag) {
        const struct mag_cal *m = &s->mag;
        const bool fitted = m->state == CAL_STATE_FITTED || m->state == CAL_STATE_FAILED;
        v[0] = m->state; v[1] = m->reason; v[2] = m->points;
        for (unsigned i = 0; i < 3u; ++i) {
            const float half = .5f * (float)(m->max[i] - m->min[i]);
            v[3u + i] = m->any ? round_i(half) : 0;
        }
        v[6] = fitted ? round_i(m->residual * 10000.f) : -1;
        v[7] = fitted ? round_i(m->span * 1000.f) : -1;
        for (unsigned i = 0; i < 3u; ++i) {
            v[8u + i] = round_i((fitted ? m->offset[i] : s->stored.mag_offset[i]) * 10.f);
            v[11u + i] = micro(fitted ? m->scale[i] : s->stored.mag_scale[i]);
        }
        v[14] = s->stored.flags;
        v[15] = fitted ? round_i(m->radius) : 0;
        v[16] = m->covered; v[17] = s->mag_ok;
    } else {
        const struct accel_cal *a = &s->accel;
        const bool fitted = a->state == CAL_STATE_FITTED || a->state == CAL_STATE_FAILED;
        v[0] = a->state; v[1] = a->reason; v[2] = a->faces; v[3] = a->face; v[4] = a->progress; v[5] = a->points;
        v[6] = fitted ? round_i(a->residual * 1e5f) : -1;
        for (unsigned i = 0; i < 3u; ++i) {
            v[7u + i] = round_i((fitted ? a->bias[i] : s->stored.accel_bias[i]) * 1e5f);
            v[10u + i] = micro(fitted ? a->scale[i] : s->stored.accel_scale[i]);
        }
        v[13] = s->stored.flags;
        v[14] = s->stored.accel_residual;
        v[15] = s->accel_ok; v[16] = a->note; v[17] = a->last_face;
    }
    *count = SENSOR_CAL_REPLY;
    return 0u;
}
