#pragma once
#include "onboard.h"
#include "roll.h"
typedef enum { HIL_START, HIL_SET, HIL_REFERENCE, HIL_KEEPALIVE, HIL_STOP } HilOperation;
enum { HIL_LEASE_MS=2000 };
enum { HIL_STOP_NONE, HIL_STOP_OPERATOR, HIL_STOP_TIMEOUT, HIL_STOP_SENSOR,
       HIL_STOP_PHASE, HIL_STOP_RESET };
/* Commands copy settings; motion owns estimator resets and control output. */
const char *hil_request(HilOperation op,uint32_t id,uint32_t value,const int32_t args[6],unsigned source);
bool hil_enabled(void);
void hil_reset(void);
void hil_fault(void);
bool hil_step(uint32_t time_us,const EstimatorControlSample *sample,const RollConfig *flight_config,RollOutput *output);
void hil_report(void);
float hil_integral(void); /* Motion-owner telemetry only. */
