#include "devices.h"
/* Both devices occupy I2C1. Only this task issues transactions on the bus. */
void ReadEnvironmentTask(void *argument) {
    (void)argument;
    bool baro = false, hub = false;
    uint32_t next_baro = 0, next_hub = 0, generation = setup_generation();
    for (;;) {
        service_alive(TASK_ENV);
        uint32_t now = HAL_GetTick();
        if (generation != setup_generation()) {
            generation = setup_generation();
            baro = false;
            hub = false;
            next_baro = next_hub = now;
        }
        if (!ATLAS_GROUND && (int32_t)(now - next_baro) >= 0) {
            baro = baro ? ms_poll() : ms_start();
            set_device_status(DEV_MS, baro ? 0 : 1);
            next_baro = now + (baro ? 2 : 3000);
        }
        if (!ATLAS_GROUND && (int32_t)(now - next_hub) >= 0) {
            /* SH-2 boot/configuration can block for seconds on this shared bus.
             * Do it only in Calibration, excluding an On-Pad transition until
             * it finishes. A failed auxiliary hub must not repeatedly stall the
             * pressure/flight-state owner once armed for launch. */
            if (hub || calibration_work_begin()) {
                bool starting = !hub;
                int result = starting ? bno_start() : bno_poll();
                if (starting) calibration_work_end();
                hub = result == 0;
                set_device_status(DEV_BNO, result);
                next_hub = HAL_GetTick() + (hub ? 2 : 10000);
            }
        }
        osDelay(ATLAS_GROUND ? 500 : 1);
    }
}
