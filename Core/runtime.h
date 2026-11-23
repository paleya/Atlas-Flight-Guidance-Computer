#pragma once
#include "recorder.h"
#include "main.h"
#include "cmsis_os2.h"

typedef enum { DEV_LSM = 1, DEV_ADXL, DEV_MMC, DEV_MS, DEV_BNO, DEV_GNSS, DEV_ADC } Device;
typedef enum { TASK_MOTION, TASK_ENV, TASK_GNSS, TASK_LINK, TASK_SD, TASK_PYRO, TASK_COUNT } Service;
extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi2, hspi3;
extern UART_HandleTypeDef huart1, huart3, huart4;
extern TIM_HandleTypeDef htim2, htim15;
extern ADC_HandleTypeDef hadc1, hadc3;
extern IWDG_HandleTypeDef hiwdg1;

void app_init(void);
/* Capture RCC RSR once, before clearing sticky reset flags at startup. */
void app_set_reset_flags(uint32_t flags);
void app_supervisor(void);
bool take_log_record(Record *result);
bool recorder_log_drained(void);
void set_device_status(Device device, int result);
void service_alive(Service service);
void publish_pressure(Record *sample);
uint32_t setup_generation(void);
/* Serialize blocking calibration work with the Calibration -> On-Pad command. */
bool calibration_work_begin(void);
void calibration_work_end(void);
void buzzer_service(Phase stage);
void acquire_adc(void);
void serial_begin(void);
void motion_irq(void);
void bno_irq(void);
void gnss_pps_irq(uint32_t capture_us);
extern volatile uint32_t imu_edges, pps_overruns, gnss_bad;
