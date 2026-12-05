#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "../Helpers/baro_guard.h"

enum { ESKF_N = 15, ESKF_M = 6, ESKF_ALIGN_SAMPLES = 2000 };
#define ESKF_GRAVITY 9.80665f

/* Body: X nose, Y right, Z down. Hamilton q = [w,x,y,z], Body -> NED.
 * Right/local attitude error: q_true = q * Exp(delta_theta). All SI, float. */
typedef struct {
    float p[3], v[3], q[4], bg[3], ba[3];
} EskfState;

typedef struct {
    /* Per-sample variances (not spectral densities): Qv,Qtheta = variance*dt^2.
     * Convert measured noise densities using the sensor's equivalent bandwidth. */
    float accel_var_lsm, accel_var_adxl, gyro_var;
    /* Bias random-walk spectral densities squared: Qbias = variance*dt. */
    float gyro_bias_var, accel_bias_var;
    float initial_variance[ESKF_N];
    float baro_var, baro_transonic_gain, mag_var, mag_norm_tolerance;
    float gate_baro, gate_mag, gate_gnss;
    float mag_offset[3], mag_softiron[3][3], declination_rad;
    float alignment_accel_tolerance, alignment_gyro_limit;
    float alignment_accel_std, alignment_gyro_std;
    float max_dt;
} EskfConfig;

typedef struct {
    float gyro[3], lsm[3], adxl[3], dt;
    bool adxl_valid;
} EskfImu;

typedef enum {
    ESKF_OK, ESKF_REJECTED, ESKF_INVALID, ESKF_NOT_READY,
    ESKF_STALE, ESKF_BUSY, ESKF_FULL, ESKF_NUMERIC
} EskfResult;

/* Scratch belongs to the instance, never the interrupt/task stack. Single owner.
 * Neither the core nor navigation allocates memory or performs I/O. */
typedef struct {
    float a[ESKF_N][ESKF_N], b[ESKF_N][ESKF_N], c[ESKF_N][ESKF_N];
    float h[ESKF_M][ESKF_N], ph[ESKF_N][ESKF_M], k[ESKF_N][ESKF_M];
    float s[ESKF_M][ESKF_M];
} EskfWorkspace;

typedef struct {
    EskfConfig config;
    EskfState x;
    float p[ESKF_N][ESKF_N];
    float pressure_ref_pa, temperature_ref_k, mag_ref_n[3], mag_ref_norm;
    float last_nis;
    bool aligned, high_g;
    BaroGuard baro_guard;
    EskfWorkspace work;
} Eskf;

typedef struct {
    uint32_t count;
    float gyro[3], accel[3], gyro_m2[3], accel_m2[3];
} EskfAlignment;

/* Defaults are starting values for bench work, not calibrated flight parameters. */
void eskf_default_config(EskfConfig *config);
bool eskf_init(Eskf *filter, const EskfConfig *config);
/* 2000 consecutive quiet samples; returns NOT_READY until the window is full.
 * mag is raw Body-frame field in uT; the configured hard/soft-iron map is applied.
 * Missing references at completion restart the quiet window. */
EskfResult eskf_align(Eskf *filter, EskfAlignment *alignment, const EskfImu *imu,
                      const float mag[3], float pressure_pa, float temperature_k);
EskfResult eskf_predict(Eskf *filter, const EskfImu *imu);
/* Times a rounding-level negative pivot of the covariance was raised instead of faulting (eskf.c). */
extern uint32_t eskf_pivot_repairs;
EskfResult eskf_baro(Eskf *filter, float pressure_pa);
EskfResult eskf_mag(Eskf *filter, const float raw_body_ut[3]);
EskfResult eskf_gnss(Eskf *filter, const float position[3], const float velocity[3],
                     const float variance[6]);
/* Exposed for frame conversions and numerical verification. */
void eskf_rotation(const float q[4], float r[3][3]);
void eskf_exp(const float rotation[3], float q[4]);
void eskf_multiply(const float left[4], const float right[4], float product[4]);
void eskf_calibrate_mag(const EskfConfig *config, const float raw[3], float calibrated[3]);
