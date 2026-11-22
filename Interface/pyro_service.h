#pragma once
#include "pyro.h"
/* Calibration-only configuration/arming/manual commands; disarm allowed anytime. */
const char *pyro_command(unsigned action,unsigned channel,unsigned mode,int32_t altitude_mm);
void pyro_sense(uint32_t sample_ms,const Continuity *continuity);
bool pyro_hil_inhibit(bool enabled);
void pyro_service_poll(void); /* Sole pyro task owner; one bounded service cycle. */
void PyroTask(void *argument);
enum { PYRO_CMD_CONFIG, PYRO_CMD_ARM, PYRO_CMD_DISARM, PYRO_CMD_FIRE };
