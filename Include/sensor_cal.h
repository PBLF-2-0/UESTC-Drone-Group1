#ifndef SENSOR_CAL_H
#define SENSOR_CAL_H
/* Sensor calibrations (ACAL/MCAL) and vibration statistics.
 *
 * Accelerometer (ACAL): six-orientation ellipsoid fit, hand-held. The board
 * captures a pose by itself whenever it has been still for CAL_STILL_MS (all
 * gyro rates below CAL_STILL_RATE and the accelerometer standard deviation
 * below CAL_STILL_ACCEL over that time). A pose counts for the face (+X, -X,
 * +Y, -Y, +Z, -Z) its gravity points along when it is within about 35 degrees
 * of it; a pose at least 15 degrees from every earlier one is kept as an extra
 * point (at most ACAL_POINTS). Once all six faces are in, bias and scale per
 * axis are fitted so that every pose reads 1 g:  a_cal = (a_raw - bias) * scale
 * (g). The orientations need not be exact; only the magnitude of gravity is
 * used. With exactly six poses the fit has no redundancy (residual ~0) and
 * only the plausibility bounds protect it; extra poses make the residual check
 * meaningful (the ground station asks for two).
 *
 * Magnetometer (MCAL): hard and soft iron (axis-aligned ellipsoid): turn the
 * craft through every direction; samples at least 15 % of the field apart are
 * kept (at most MCAL_POINTS) and fitted:  m_cal = (m_raw - offset) * scale,
 * scale normalised so that the calibrated field radius stays in raw counts.
 * Off-diagonal soft iron is not modelled. When full, a new sample replaces one
 * of the two closest kept samples if it is farther from all of them, so the
 * set stays spread over every direction turned through.
 *
 * Axes: the sensor's own (GY-87: x forward, y left, z up). A face is the
 * sensor axis that points up (reads +1 g): +Z level upright, -Z upside down,
 * +X nose up, -X nose down, +Y left side up (resting on the right side),
 * -Y right side up. Faces are numbered 1..6 in that bit order: +X, -X, +Y,
 * -Y, +Z, -Z. The stage observation turns these into forward, right, down. */
#include <stdbool.h>
#include <stdint.h>

enum { ACAL_POINTS = 12, MCAL_POINTS = 64, ACAL_FACES = 6, VIB_CLIP_RAW = 32760 };
/* Session states and failure reasons, as the ACAL / MCAL replies report them. */
enum sensor_cal_state { CAL_STATE_IDLE, CAL_STATE_RUNNING, CAL_STATE_FITTED, CAL_STATE_FAILED };
enum sensor_cal_reason {
    CAL_REASON_NONE, CAL_REASON_FIT,      /* fit did not converge */
    CAL_REASON_BIAS,                      /* offset out of range */
    CAL_REASON_SCALE,                     /* scale out of range */
    CAL_REASON_RESIDUAL,                  /* residual above the parameter */
    CAL_REASON_POINTS,                    /* not enough poses or samples yet */
    CAL_REASON_SPAN,                      /* magnetometer: an axis not turned through enough */
    CAL_REASON_SENSOR,                    /* sensor data missing */
    CAL_REASON_BUSY,                      /* motors running or a run started */
    /* Why the last still window did not become a pose (ACAL "capture note"). */
    CAL_NOTE_MOVING = 20,                 /* turning faster than the still rate */
    CAL_NOTE_NOISY,                       /* accelerometer not steady (hand shaking) */
    CAL_NOTE_GRAVITY,                     /* magnitude not near 1 g: not resting */
    CAL_NOTE_BETWEEN,                     /* more than 35 deg from every face */
    CAL_NOTE_REPEAT,                      /* within 15 deg of a pose already taken */
    CAL_NOTE_FULL                         /* ACAL_POINTS poses already taken */
};

/* What is stored in the settings and applied. flags bit 0: accelerometer
 * valid, bit 1: magnetometer valid; a cleared bit applies the identity. */
enum { SENSOR_CAL_ACCEL = 1u, SENSOR_CAL_MAG = 2u };
struct sensor_calibration {
    uint8_t flags;
    float accel_bias[3];   /* g */
    float accel_scale[3];
    float mag_offset[3];   /* raw counts */
    float mag_scale[3];
    uint16_t accel_residual; /* micro-g RMS at the save */
    uint16_t mag_residual;   /* 0.1 permille of the field RMS at the save */
};
void sensor_cal_identity(struct sensor_calibration *c);
/* Bounds a stored calibration must meet (else that part is dropped). */
bool sensor_cal_accel_plausible(const float bias[3], const float scale[3]);
bool sensor_cal_mag_plausible(const float offset[3], const float scale[3]);

/* 1 s window standard deviation per axis of raw accelerometer samples and the
 * count of samples with any axis at full scale (|raw| >= VIB_CLIP_RAW). */
struct vib_stats {
    int64_t sum2[3];
    int32_t sum[3];
    int16_t first[3];
    unsigned n;
    uint32_t clip;
    float std[3];          /* m/s^2, last complete window */
    bool ready;
};
void vib_sample(struct vib_stats *v, const int16_t raw[3], unsigned window, float g_per_count);

struct cal_still_params {
    uint32_t still_ms;     /* time still before a pose is captured */
    float rate_max;        /* rad/s */
    float accel_std_max;   /* g */
    float residual_max;    /* accelerometer: g RMS; magnetometer: fraction of the field RMS */
    float span_min;        /* magnetometer: per-axis span as a fraction of the field diameter */
};

struct accel_cal {
    /* note: 0 the last still window was taken, else CAL_NOTE_*; last_face:
     * face (1..6) of the last pose taken, 0 none */
    uint8_t state, reason, faces, face, points, note, last_face;
    uint16_t progress;     /* permille of the still time reached */
    float point[ACAL_POINTS][3];
    /* still window */
    float sum[3], sum2[3], first[3];
    uint32_t still_ms, n;
    /* fit */
    float bias[3], scale[3], residual;
};
void accel_cal_start(struct accel_cal *c);
void accel_cal_cancel(struct accel_cal *c);
/* raw accelerometer in g, gyro in rad/s, time since the previous sample. */
void accel_cal_sample(struct accel_cal *c, const float g[3], const float rate[3], uint32_t dt_ms,
                      const struct cal_still_params *p);
/* Fit the captured points; also used directly by the tests. */
bool accel_cal_fit(struct accel_cal *c, const struct cal_still_params *p);
/* Drop every pose of face (1..6) and collect it again (state RUNNING, fit
 * cleared); the other faces stay. False when no session is open or face is
 * out of range. A face not taken changes nothing. */
bool accel_cal_redo(struct accel_cal *c, unsigned face);

struct mag_cal {
    /* covered: bit 0 +X, 1 -X, 2 +Y, 3 -Y, 4 +Z, 5 -Z: a kept sample whose
     * component along that direction exceeds half the field (centre and field
     * from the samples so far), so the wizard can say which way to turn next */
    uint8_t state, reason, points, covered, pair_a; /* pair_a: one of the two closest kept samples */
    float pair_d2;                                /* their squared distance */
    int16_t point[MCAL_POINTS][3];
    int16_t min[3], max[3];
    bool any;
    float offset[3], scale[3], radius, residual, span;
};
void mag_cal_start(struct mag_cal *c);
void mag_cal_cancel(struct mag_cal *c);
/* Collects while a session is open: RUNNING, and after a fit until it is
 * saved, cancelled or restarted. A fit stays as it was until the next fit. */
void mag_cal_sample(struct mag_cal *c, const int16_t raw[3]);
/* Fit what has been collected; FITTED or FAILED with a reason. */
bool mag_cal_fit(struct mag_cal *c, const struct cal_still_params *p);

/* Apply a stored calibration. */
void sensor_cal_accel(const struct sensor_calibration *c, const float raw_g[3], float out_g[3]);
void sensor_cal_mag(const struct sensor_calibration *c, const int16_t raw[3], float out[3]);
/* After a new accelerometer calibration: the level trim (0.01 deg, roll and
 * pitch) that keeps the same frame level. False (trim unchanged) when the
 * result falls outside +-limit. */
bool sensor_cal_retrim(const struct sensor_calibration *before, const struct sensor_calibration *after,
                       int16_t trim_cdeg[2], int16_t limit);

/* ACAL / MCAL requests (stage link). One session per sensor; stored is the
 * calibration in use and in the settings, owned by the motor task. */
struct cal_session {
    struct accel_cal accel;
    struct mag_cal mag;
    struct sensor_calibration stored, before; /* before: stored prior to the last change */
    bool accel_ok, mag_ok;                    /* fresh data of that sensor (start refused otherwise) */
    bool changed;                             /* the last request changed stored */
};
enum { SENSOR_CAL_REPLY = 18 };
/* n arguments: none = query, 0 cancel, 1 start, 2 save (MCAL: fit, then
 * save), 3 remove the stored calibration. locked: a run, the bench or motor
 * output; then only query and cancel are accepted (status 3). Status 2 with
 * *failure = enum sensor_cal_reason when save is refused or start finds no sensor.
 * Extended calibration commands:
 *   ACAL,4,face (face 1..6 in the bitmap's order): drop that face's poses and
 *     collect it again, the other faces kept; the fit is cleared (state 1)
 *     until all six are in again. Reply as the query.
 *   MCAL,4: fit what has been collected without saving (state 2 passed, 3
 *     refused with the reason; values 6..15 show the fit). The session keeps
 *     collecting; the fit shown stays until the next MCAL,4. MCAL,2 then
 *     saves a passing fit exactly as shown; after a refused fit, or without
 *     MCAL,4, it fits everything collected and saves if that passes.
 *   Both: status 2 with CAL_REASON_POINTS when no session is open.
 *   ACAL,5,bx,by,bz,sx,sy,sz,res / MCAL,5,ox,oy,oz,sx,sy,sz,res: write an
 *     archived calibration back (ACAL bias 10 ug, MCAL offset 0.1 count,
 *     scale ppm, residual ACAL ug / MCAL 0.1 permille); refused (status 2,
 *     CAL_REASON_RESIDUAL) unless plausible; not while locked (status 3).
 * Reply, SENSOR_CAL_REPLY values:
 *   ACAL: 0 state (0 idle, 1 collecting, 2 fitted, 3 fit refused), 1 reason
 *         (enum sensor_cal_reason), 2 faces taken bitmap (bit 0 +X, 1 -X, 2 +Y,
 *         3 -Y, 4 +Z, 5 -Z), 3 face the board is in now (1..6 in that
 *         order, 0 between faces), 4 still progress 0..100 %, 5 poses taken,
 *         6 fit residual 10 ug (-1 no fit), 7..9 bias x/y/z 10 ug, 10..12
 *         scale x/y/z ppm (fit, else stored), 13 stored flags, 14 stored
 *         residual ug, 15 sensor ok, 16 capture note (0 last still window
 *         taken or none yet, else CAL_NOTE_*), 17 face of the last pose taken
 *   MCAL: 0 state, 1 reason, 2 samples kept, 3..5 half-span x/y/z counts,
 *         6 residual 0.1 permille (-1 no fit), 7 smallest span permille of
 *         the diameter (-1), 8..10 offset x/y/z 0.1 count, 11..13 scale x/y/z
 *         ppm (fit, else stored), 14 stored flags, 15 field radius counts
 *         (0 no fit), 16 directions covered bitmap, 17 sensor ok */
unsigned sensor_cal_request(struct cal_session *s, bool mag, unsigned n, const int32_t *arg, bool locked,
                            const struct cal_still_params *p, int32_t *v, unsigned *count, int *failure);
#endif
