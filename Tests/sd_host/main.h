#pragma once
#include <stdint.h>
typedef struct { unsigned unused; } I2C_HandleTypeDef, SPI_HandleTypeDef, UART_HandleTypeDef,
    ADC_HandleTypeDef, IWDG_HandleTypeDef, TIM_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { HAL_SD_CARD_TRANSFER, HAL_SD_CARD_SENDING, HAL_SD_CARD_ERROR,
    HAL_SD_CARD_DISCONNECTED } HAL_SD_CardStateTypeDef;
typedef struct {
    void *Instance;
    struct { unsigned ClockEdge, ClockPowerSave, BusWide, HardwareFlowControl, ClockDiv; } Init;
    struct { uint32_t LogBlockNbr; } SdCard;
} SD_HandleTypeDef;
extern SD_HandleTypeDef hsd1;
#define SDMMC1 ((void *)1)
#define SD_DET_GPIO_Port ((void *)2)
#define SD_DET_Pin 3
enum { GPIO_PIN_RESET, GPIO_PIN_SET, SDMMC_CLOCK_EDGE_RISING,
    SDMMC_CLOCK_POWER_SAVE_DISABLE, SDMMC_BUS_WIDE_4B, SDMMC_HARDWARE_FLOW_CONTROL_ENABLE };
uint32_t HAL_GetTick(void);
unsigned HAL_GPIO_ReadPin(void *port, unsigned pin);
HAL_StatusTypeDef HAL_SD_Init(SD_HandleTypeDef *sd);
HAL_StatusTypeDef HAL_SD_DeInit(SD_HandleTypeDef *sd);
HAL_SD_CardStateTypeDef HAL_SD_GetCardState(SD_HandleTypeDef *sd);
HAL_StatusTypeDef HAL_SD_ReadBlocks(SD_HandleTypeDef *sd, uint8_t *data, uint32_t sector, uint32_t count, uint32_t timeout);
HAL_StatusTypeDef HAL_SD_WriteBlocks(SD_HandleTypeDef *sd, uint8_t *data, uint32_t sector, uint32_t count, uint32_t timeout);
