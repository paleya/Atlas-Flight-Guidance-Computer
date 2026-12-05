#pragma once
#include <stdint.h>
#include <stdbool.h>
/* Recorder only. PCB PWM3..PWM6 = PE9/11/13/14 = TIM1 CH1..CH4.
 * All four channels share a 3003us frame and atomic preload publication. */
void servo_pwm_init(void);
void servo_pwm_write(const uint16_t pulse_us[4], uint32_t sample_us);
void servo_pwm_neutral(void);
uint32_t servo_pwm_timeouts(void);
void servo_pwm_enable(bool enabled);
