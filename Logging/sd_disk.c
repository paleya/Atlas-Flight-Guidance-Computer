#include "runtime.h"
#include "sdmmc.h"
#include "diskio.h"
#include "ff.h"

static bool initialized;
static bool inserted(void) {
    return HAL_GPIO_ReadPin(SD_DET_GPIO_Port, SD_DET_Pin) == GPIO_PIN_RESET;
}
static bool card_ready(void) {
    uint32_t start = HAL_GetTick();
    while (inserted() && HAL_GetTick() - start < 500) {
        HAL_SD_CardStateTypeDef s = HAL_SD_GetCardState(&hsd1);
        if (s == HAL_SD_CARD_TRANSFER) {
            return true;
        }
        if (s == HAL_SD_CARD_ERROR || s == HAL_SD_CARD_DISCONNECTED) {
            break;
        }
        osDelay(1);
    }
    return false;
}
DSTATUS disk_status(BYTE drive) {
    if (drive) {
        return STA_NOINIT;
    }
    if (!inserted()) {
        initialized = false;
        return STA_NODISK | STA_NOINIT;
    }
    return initialized ? 0 : STA_NOINIT;
}
DSTATUS disk_initialize(BYTE drive) {
    if (drive) return STA_NOINIT;
    initialized = false;
    if (!inserted()) {
        return STA_NOINIT;
    }
    if (hsd1.Instance == SDMMC1) {
        if (HAL_SD_DeInit(&hsd1) != HAL_OK) return STA_NOINIT;
    }
    hsd1.Instance = SDMMC1;
    hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
    hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
    hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
    hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
    hsd1.Init.ClockDiv = 1;
    initialized = HAL_SD_Init(&hsd1) == HAL_OK && card_ready();
    return initialized ? 0 : STA_NOINIT;
}
static DRESULT finish(HAL_StatusTypeDef status) {
    if (status == HAL_OK && card_ready()) {
        return RES_OK;
    }
    initialized = false;
    return RES_ERROR;
}
DRESULT disk_read(BYTE drive, BYTE *dst, DWORD sector, UINT n) {
    if (!n || !dst) {
        return RES_PARERR;
    }
    if (disk_status(drive)) {
        return RES_NOTRDY;
    }
    if (sector >= hsd1.SdCard.LogBlockNbr || n > hsd1.SdCard.LogBlockNbr - sector)
        return RES_PARERR;
    return finish(HAL_SD_ReadBlocks(&hsd1, dst, sector, n, 500));
}
DRESULT disk_write(BYTE drive, const BYTE *src, DWORD sector, UINT n) {
    if (!n || !src) {
        return RES_PARERR;
    }
    if (disk_status(drive)) {
        return RES_NOTRDY;
    }
    if (sector >= hsd1.SdCard.LogBlockNbr || n > hsd1.SdCard.LogBlockNbr - sector)
        return RES_PARERR;
    return finish(HAL_SD_WriteBlocks(&hsd1, (uint8_t *)src, sector, n, 500));
}
DRESULT disk_ioctl(BYTE drive, BYTE cmd, void *arg) {
    if (cmd != CTRL_SYNC && !arg) return RES_PARERR;
    if (disk_status(drive)) {
        return RES_NOTRDY;
    }
    switch (cmd) {
    case CTRL_SYNC:
        return finish(HAL_OK);
    case GET_SECTOR_COUNT:
        *(DWORD *)arg = hsd1.SdCard.LogBlockNbr;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *(WORD *)arg = 512;
        return RES_OK;
    case GET_BLOCK_SIZE:
        *(DWORD *)arg = 1;
        return RES_OK;
    default:
        return RES_PARERR;
    }
}
void sd_forget(void) {
    initialized = false;
}
