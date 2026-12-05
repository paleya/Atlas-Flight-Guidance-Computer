#include "runtime.h"
#include "diskio.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"SD disk line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
SD_HandleTypeDef hsd1;
static uint32_t tick;
static bool present = true;
static unsigned transfers, init_calls;
static HAL_StatusTypeDef init_result, deinit_result, io_result;
static HAL_SD_CardStateTypeDef state;
uint32_t HAL_GetTick(void) { return tick; }
void osDelay(uint32_t ms) { CHECK(ms == 1); tick += ms; }
unsigned HAL_GPIO_ReadPin(void *port, unsigned pin) {
    CHECK(port == SD_DET_GPIO_Port && pin == SD_DET_Pin);
    return present ? GPIO_PIN_RESET : GPIO_PIN_SET;
}
HAL_StatusTypeDef HAL_SD_Init(SD_HandleTypeDef *sd) {
    CHECK(sd == &hsd1); init_calls++; hsd1.SdCard.LogBlockNbr = 2048; return init_result;
}
HAL_StatusTypeDef HAL_SD_DeInit(SD_HandleTypeDef *sd) { CHECK(sd == &hsd1); return deinit_result; }
HAL_SD_CardStateTypeDef HAL_SD_GetCardState(SD_HandleTypeDef *sd) { CHECK(sd == &hsd1); return state; }
HAL_StatusTypeDef HAL_SD_ReadBlocks(SD_HandleTypeDef *sd, uint8_t *data, uint32_t sector, uint32_t n, uint32_t timeout) {
    CHECK(sd == &hsd1 && data && n && sector + n <= 2048 && timeout == 500);
    transfers++; return io_result;
}
HAL_StatusTypeDef HAL_SD_WriteBlocks(SD_HandleTypeDef *sd, uint8_t *data, uint32_t sector, uint32_t n, uint32_t timeout) {
    return HAL_SD_ReadBlocks(sd, data, sector, n, timeout);
}
int main(void) {
    BYTE data[512]; DWORD count;
    CHECK(disk_status(0) == STA_NOINIT && disk_initialize(0) == 0);
    CHECK(disk_ioctl(0, GET_SECTOR_COUNT, &count) == RES_OK && count == 2048);
    CHECK(disk_ioctl(0, GET_SECTOR_COUNT, NULL) == RES_PARERR);
    CHECK(disk_read(0, NULL, 0, 1) == RES_PARERR && disk_write(0, data, 0, 0) == RES_PARERR);
    CHECK(disk_read(0, data, UINT32_MAX, 2) == RES_PARERR);
    CHECK(disk_write(0, data, 2047, 2) == RES_PARERR && transfers == 0);
    CHECK(disk_read(0, data, 2047, 1) == RES_OK && transfers == 1);
    present = false;
    CHECK(disk_initialize(0) == STA_NOINIT);
    present = true;
    CHECK(disk_status(0) == STA_NOINIT); /* Reinsertion needs real reinitialization. */
    CHECK(disk_initialize(0) == 0);
    io_result = HAL_ERROR;
    CHECK(disk_write(0, data, 0, 1) == RES_ERROR && disk_status(0) == STA_NOINIT);
    CHECK(disk_write(0, data, 0, 1) == RES_NOTRDY);
    io_result = HAL_OK;
    deinit_result = HAL_ERROR;
    unsigned before = init_calls;
    CHECK(disk_initialize(0) == STA_NOINIT && init_calls == before);
    deinit_result = HAL_OK;
    CHECK(disk_initialize(0) == 0);
    state = HAL_SD_CARD_SENDING;
    tick = UINT32_MAX - 250;
    uint32_t started = tick;
    CHECK(disk_ioctl(0, CTRL_SYNC, NULL) == RES_ERROR);
    CHECK(tick - started == 500 && disk_status(0) == STA_NOINIT);
    state = HAL_SD_CARD_TRANSFER;
    CHECK(disk_initialize(0) == 0);
    state = HAL_SD_CARD_ERROR;
    CHECK(disk_read(0, data, 0, 1) == RES_ERROR);
    state = HAL_SD_CARD_TRANSFER;
    init_result = HAL_ERROR;
    CHECK(disk_initialize(0) == STA_NOINIT);
    init_result = HAL_OK;
    CHECK(disk_initialize(0) == 0);
    present = false;
    CHECK(disk_status(0) == (STA_NODISK | STA_NOINIT));
    CHECK(disk_read(1, data, 0, 1) == RES_NOTRDY);
    puts("SD transfer bounds, stalls, clock wrap, removal, and recovery checked");
    return 0;
}
