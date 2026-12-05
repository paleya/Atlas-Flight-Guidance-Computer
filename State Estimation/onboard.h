#pragma once
#include "record.h"
#include "eskf.h"
#include "kinematics.h"

typedef struct {
    uint32_t samples, missed_samples, accepted[3], rejected[3], invalid[3];
    uint32_t time_failures, inbox_overruns, worst_step_us, worst_replay_us;
    bool aligned, valid, replaying, origin_set;
} EstimatorStatus;
/* init/reset, high-g, magnetic, and step: motion-task owner only.
 * pressure/pvt: bounded mailbox copies callable from their acquisition tasks.
 * Background replay: lower-priority GNSS-task owner, private math scratch.
 * Snapshot: coherent copy under a short critical section, no matrix lock. */
void estimator_init(void);
/* Motion owner: reset on entry/exit, permit Calibration alignment for HIL.
 * Scenario position/velocity never enter this estimator. */
void estimator_bench_mode(bool enabled);
void estimator_high_g(const Record *sample, uint32_t time_us);
void estimator_magnetic(const Record *sample, uint32_t time_us);
/* Call after observer publication sets PRESSURE.value[6] raw validity and
 * value[9] acquisition trust; both must be true for measurement correction.
 * Raw references remain available for stationary alignment; untrusted pressure
 * never corrects an aligned estimate, including delayed GNSS replay. */
void estimator_pressure(const Record *sample, uint32_t time_us);
void estimator_pvt(const uint8_t pvt[92], uint32_t arrival_us, uint32_t pps_us, bool have_pps);
void estimator_step(const Record *imu, uint32_t time_us, Phase phase);
void estimator_gap(uint32_t missed);
void estimator_timing(uint32_t elapsed_us);
/* Lower-priority GNSS task only; matrix replay is preemptible by motion. */
void estimator_background(void);
void estimator_replay_timing(uint32_t elapsed_us);
bool estimator_snapshot(EskfState *state, EstimatorStatus *status);
typedef struct {
    EskfState state;
    Kinematics motion;
    float gyro_x_rad_s, axial_specific_force, pad_msl_m;
    uint32_t time_us;
    bool valid, have_pad_msl, faulted;
} EstimatorControlSample;
bool estimator_control_sample(EstimatorControlSample *sample);
/* Motion owner. The last fault: reason, detail, samples processed since the reset before it,
 * its sample time (us) and how many faults since power-on. Reason codes: see onboard.c. */
void estimator_last_fault(uint32_t out[5]);
/* Calibration command, applied after the next successful pad alignment. */
bool estimator_initial_state(const int32_t position_velocity_mm[6]);
