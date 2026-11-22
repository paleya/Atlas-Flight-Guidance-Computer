#include "runtime.h"
#include "FreeRTOS.h"
#include "task.h"
/* Requests are consumed by the supervisor. TIM15 is dedicated to the differential sounder. */
static volatile unsigned requested_hz, requested_ms;
static uint32_t stop_ms;
static bool playing;
void buzzer_request(unsigned hz, unsigned ms) {
    if (hz < 300 || hz > 10000 || !ms || ms > 2000) {
        return;
    }
    taskENTER_CRITICAL();
    requested_hz = hz;
    requested_ms = ms;
    taskEXIT_CRITICAL();
}
static void stop(void) {
    HAL_TIM_PWM_Stop(&htim15, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim15, TIM_CHANNEL_2);
    playing = false;
}
void buzzer_service(Phase stage) {
    static bool started;
    static Phase previous;
    static uint32_t last_pulse;
    uint32_t now = HAL_GetTick();
    unsigned period = stage == ON_PAD ? 750 : (stage == CALIBRATION || stage == LANDED ? 3000 : 0);
    bool entering = !started || previous != stage;
    started = true;
    previous = stage;
    taskENTER_CRITICAL();
    unsigned hz = requested_hz, ms = requested_ms;
    requested_hz = 0;
    taskEXIT_CRITICAL();
    if (playing && (entering || (int32_t)(now - stop_ms) >= 0)) {
        stop();
    }
    if (!period) return;
    if (!hz || stage != CALIBRATION) {
        if (playing || (!entering && now - last_pulse < period)) return;
        hz = 4800;
        ms = 150;
    }
    last_pulse = now;
    if (playing) {
        stop();
    }
    uint32_t counts = (1000000u + hz / 2) / hz;
    __HAL_TIM_SET_AUTORELOAD(&htim15, counts - 1);
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = counts / 2;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    if (HAL_TIM_PWM_ConfigChannel(&htim15, &oc, TIM_CHANNEL_1) != HAL_OK) {
        return;
    }
    oc.OCMode = TIM_OCMODE_PWM2;
    if (HAL_TIM_PWM_ConfigChannel(&htim15, &oc, TIM_CHANNEL_2) != HAL_OK) {
        return;
    }
    __HAL_TIM_SET_COUNTER(&htim15, 0);
    htim15.Instance->EGR = TIM_EGR_UG;
    if (HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2) != HAL_OK) {
        stop();
        return;
    }
    playing = true;
    stop_ms = HAL_GetTick() + ms;
}
