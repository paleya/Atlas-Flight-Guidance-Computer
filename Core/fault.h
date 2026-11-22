#pragma once
/* Fatal exception path: no HAL, RTOS, allocation, delays or peripheral starts. */
void fault_outputs_off(void);
