#pragma once
#include "onboard.h"
#include "roll.h"
typedef enum { HIL_START, HIL_SET, HIL_REFERENCE, HIL_KEEPALIVE, HIL_STOP, HIL_SCENARIO } HilOperation;
typedef enum { HIL_SOURCE_IMU = 0, HIL_SOURCE_SYNTHETIC = 1 } HilSource;
typedef enum {
    HIL_COND_CLEAN = 0,
    HIL_COND_NOISE = 1,
    HIL_COND_SPIKES = 2,
    HIL_COND_DROPOUT = 3,
    HIL_COND_MIXED = 4
} HilCondition;
typedef enum {
    HIL_PROFILE_HOLD = 0,
    HIL_PROFILE_STEP = 1,
    HIL_PROFILE_RAMP = 2,
    HIL_PROFILE_SINE = 3
} HilProfile;
enum { HIL_LEASE_MS=2000 };
enum { HIL_STOP_NONE, HIL_STOP_OPERATOR, HIL_STOP_TIMEOUT, HIL_STOP_SENSOR,
       HIL_STOP_PHASE, HIL_STOP_RESET };
/* Commands copy settings; motion owns estimator resets and control output. */
const char *hil_request(HilOperation op,uint32_t id,uint32_t value,const int32_t args[6],unsigned source);
bool hil_enabled(void);
void hil_reset(void);
void hil_fault(void);
/* Motion owner, on a late/missed sample: true when the active session is a rate-only one that
 * carries on (ATLAS_HIL_ADRC, real IMU, stop-the-roll law). False: apply the full fault. */
bool hil_ride_through(void);
bool hil_step(uint32_t time_us,const EstimatorControlSample *sample,const RollConfig *flight_config,RollOutput *output);
void hil_report(void);
float hil_integral(void); /* Motion-owner telemetry only. */
