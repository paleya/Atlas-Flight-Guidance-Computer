#include "atlas_time.h"
#include "cmsis_os2.h"

void AtlasTime_DelayMs(uint32_t ms) {
    if (ms) {
        osDelay(ms);
    }
}
AtlasStatus AtlasTime_StartCounter(TIM_HandleTypeDef *timer) {
    if (!timer || !timer->Instance) {
        return ATLAS_ERROR_ARGUMENT;
    }
    if (timer->Instance->CR1 & TIM_CR1_CEN) {
        return ATLAS_OK;
    }
    return HAL_TIM_Base_Start(timer) == HAL_OK ? ATLAS_OK : ATLAS_ERROR_IO;
}
