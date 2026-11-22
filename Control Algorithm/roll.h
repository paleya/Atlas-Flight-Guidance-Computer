#pragma once
#include "eskf.h"

#define ROLL_PI 3.14159265358979323846f
#define ROLL_DEG (ROLL_PI / 180.0f)
#define ROLL_SERVO_LIMIT (50.0f * ROLL_DEG)
enum { ROLL_CHANNELS = 4, ROLL_NEUTRAL_US = 1520 };
typedef enum { ROLL_PAD, ROLL_BOOST, ROLL_COAST, ROLL_APOGEE_DESCENT } RollPhase;
typedef enum {
    ROLL_MODEL_OK, ROLL_MODEL_LIMITED, ROLL_MODEL_NOT_READY,
    ROLL_MODEL_DOMAIN, ROLL_MODEL_NONMONOTONIC, ROLL_MODEL_INVALID
} RollModelResult;
/* Inverse returns the common fin angle in radians; positive generates +Mx.
 * Moment is per fin when single_fin=true, otherwise total vehicle moment.
 * LIMITED must return the closest attainable angle and freezes integration. */
typedef RollModelResult (*RollInverse)(void *context, float moment_nm, float altitude_agl_m,
                                       float speed_m_s, float *fin_rad);
/* Optional damping is TOTAL vehicle moment, with its physical sign, at p_corr. */
typedef float (*RollDamping)(void *context, float altitude_agl_m, float speed_m_s, float p_rad_s);
typedef struct {
    float linkage, trim_rad, travel_rad;
    int direction; /* +1/-1 measured on the assembled vehicle; 0 = unknown */
} RollChannel;
typedef struct {
    float natural_frequency, damping_ratio, ki, integral_limit;
    float inertia_wet, inertia_dry, burn_s; /* burn_s=0 requires wet==dry */
    float fin_limit_rad, slew_rad_s;
    RollChannel channel[ROLL_CHANNELS];
    RollInverse inverse;
    RollDamping damping;
    void *model;
    bool single_fin;
} RollConfig;
typedef struct {
    EskfState state;
    float gyro_x_rad_s, axial_specific_force;
    uint32_t time_us;
    bool valid, pad_armed, terminate, burnout;
    bool use_flight_phase;
    RollPhase flight_phase;
} RollInput;
enum {
    ROLL_INHIBIT_ESTIMATE = 1u, ROLL_INHIBIT_TIME = 2u,
    ROLL_INHIBIT_CONFIG = 4u, ROLL_INHIBIT_REFERENCE = 8u,
    ROLL_INHIBIT_ENVELOPE = 16u, ROLL_INHIBIT_MODEL = 32u,
    ROLL_INHIBIT_ATTITUDE = 64u
};
typedef struct {
    RollPhase phase;
    RollModelResult model_result;
    uint32_t inhibit;
    bool active, saturated;
    float roll_rad, error_rad, rate_rad_s, acceleration_rad_s2, inertia, moment_nm;
    float altitude_input_m, speed_input_m_s, fin_rad;
    float raw[ROLL_CHANNELS], clamped[ROLL_CHANNELS], servo[ROLL_CHANNELS];
    uint16_t pwm_us[ROLL_CHANNELS];
} RollOutput;
typedef struct {
    RollConfig config;
    RollOutput output;
    float reference[4], integral, elapsed_launch_s;
    uint32_t previous_us, launch_since_us;
    bool have_time, launch_pending, have_reference, armed, seen_ascent;
} RollController;

/* Defaults include the user's 0.18 kg m^2 constant inertia, 1:1 links and +/-30deg
 * fins. Directions are deliberately unknown. No allocation or peripheral I/O. */
void roll_default_config(RollConfig *config);
bool roll_config_valid(const RollConfig *config);
void roll_init(RollController *controller, const RollConfig *config);
bool roll_set_reference(RollController *controller, const float body_to_ned[4]);
bool roll_error(const float body_to_ned[4], const float reference[4], float *error);
float roll_euler(const float q[4]); /* diagnostic only; never used for feedback */
void roll_step(RollController *controller, const RollInput *input);
void roll_neutral(RollController *controller, uint32_t reason);
