#pragma once
#include <stdbool.h>
#include <stdint.h>
/* Motion-task owner. init/reset only on pad, step after each fresh ESKF sample. */
void flight_roll_init(void);
void flight_roll_step(uint32_t sample_us);
void flight_roll_fault(void);
void flight_roll_report(void);
bool flight_roll_on_pad(void);
bool flight_servo_request(unsigned pcb_channel,int32_t millidegrees,unsigned duration_ms);
void flight_actuator_service(uint32_t now_us);
