#pragma once
#include "record.h"
#include "phase.h"

#ifndef ATLAS_GROUND
#define ATLAS_GROUND 0
#endif

/* Recorder services used by the radio task, independent of the peripheral handles. */
uint64_t uptime_ms(void);
void publish(Record *record);
bool read_latest(Kind kind, Record *result);
Phase current_phase(void);
bool mark_pad(void);
bool mark_recovered(void);
bool set_reference(int32_t pressure_pa);
void set_objective_time(uint64_t utc_ms, int source, uint32_t request);
void request_sensor_setup(void);
void buzzer_request(unsigned hz, unsigned duration_ms);
void submit_flight_motion(FlightMotion *motion);
