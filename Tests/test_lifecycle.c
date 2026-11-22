/* Run the production recorder, sounder and SD writer on the test's memory-backed FAT volume. */
#include "runtime.h"
#include "storage.h"
#include "ff.h"
#include "semphr.h"
#include <inttypes.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "lifecycle line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
static uint32_t tick;
static int critical, mutex, pulses;
static bool sounding;
static unsigned delays, idle;
static jmp_buf end_service;
static bool supervisor_once;
static TestTimer tone_timer;
TIM_HandleTypeDef htim2, htim15 = {.Instance = &tone_timer};
IWDG_HandleTypeDef hiwdg1;
volatile uint32_t imu_edges, pps_overruns, gnss_bad;
void StorageTask(void *argument);

uint32_t HAL_GetTick(void) { return tick; }
void taskENTER_CRITICAL(void) { critical++; }
void taskEXIT_CRITICAL(void) { CHECK(critical > 0); critical--; }
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &mutex; }
void xSemaphoreTake(SemaphoreHandle_t lock, uint32_t timeout) {
    CHECK(!*lock && timeout == UINT32_MAX);
    *lock = 1;
}
void xSemaphoreGive(SemaphoreHandle_t lock) { CHECK(*lock); *lock = 0; }
int HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *t, unsigned ch) {
    CHECK(t == &htim2 && ch == TIM_CHANNEL_1);
    return HAL_OK;
}
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *t, unsigned ch) { (void)t; (void)ch; return 0; }
int HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *t, TIM_OC_InitTypeDef *c, unsigned ch) {
    CHECK(t == &htim15 && c->Pulse && (ch == TIM_CHANNEL_1 || ch == TIM_CHANNEL_2));
    return HAL_OK;
}
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, unsigned ch) {
    CHECK(t == &htim15);
    if (ch == TIM_CHANNEL_1) { sounding = true; pulses++; }
    return HAL_OK;
}
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t, unsigned ch) {
    CHECK(t == &htim15);
    if (ch == TIM_CHANNEL_1) sounding = false;
    return HAL_OK;
}
void Error_Handler(void) { abort(); }
void serial_begin(void) {}
void sd_forget(void) {}
void acquire_adc(void) {}
void HAL_IWDG_Refresh(IWDG_HandleTypeDef *w) { (void)w; }
void motion_irq(void) {}
void bno_irq(void) {}
void gnss_pps_irq(uint32_t capture) { (void)capture; }
void link_poll(uint32_t now) { (void)now; }
void transport_health(Record *r) { (void)r; }
void osDelay(uint32_t ms) {
    CHECK(!critical && ++delays < 1000);
    tick += ms;
    if (supervisor_once) {
        supervisor_once = false;
        CHECK(ms == 10);
        longjmp(end_service, 1);
    }
    if (ms == 100 && recorder_log_drained() && !sd_is_open() && ++idle == 3)
        longjmp(end_service, 1);
}

static void pressure(int32_t pa) {
    Record sample = {.kind = PRESSURE, .value = {0, 0, pa}};
    publish_pressure(&sample);
}
static void word(uint8_t *p,int32_t value) {
    for (unsigned b=0;b<4;b++) p[b]=(uint8_t)((uint32_t)value>>(8*b));
}
static void flight(Record *gnss,unsigned duration,int32_t pa,int32_t msl,float axial,float vd,float ad) {
    for (unsigned n=0;n<duration;n++) {
        tick++;
        FlightMotion m={.time_ms=tick,.valid=true,.axial_force=axial,.nose_down=-1,
                        .velocity={0,0,vd},.acceleration={0,0,ad}};
        submit_flight_motion(&m);
        if (n%20==19) {
            word(gnss->pvt,tick); word(gnss->pvt+36,msl); word(gnss->pvt+56,(int32_t)(vd*1000));
            publish(gnss); pressure(pa);
        }
    }
}
static void check_card(uint32_t terminal_sequence) {
    FATFS volume;
    CHECK(f_mount(&volume, "0:", 1) == FR_OK);
    const char *events[] = {",on-pad,phase,", ",boost,phase,", ",coast,phase,", ",apogee,phase,",
                            ",apogee,apogee_report,", ",descent,phase,", ",landed,phase,"};
    unsigned seen = 0, rows = 0, files = 0;
    uint32_t last_seq = 0;
    for (;; files++) {
        char path[24];
        snprintf(path, sizeof path, "0:A%07u.CSV", files);
        FIL file;
        FRESULT opened = f_open(&file, path, FA_READ);
        if (opened == FR_NO_FILE) break;
        CHECK(opened == FR_OK);
        char bytes[9001];
        UINT got;
        CHECK(f_read(&file, bytes, sizeof bytes - 1, &got) == FR_OK && f_eof(&file));
        bytes[got] = 0;
        CHECK(!strncmp(bytes, CSV_HEADER, strlen(CSV_HEADER)) && got > strlen(CSV_HEADER));
        char *line = strtok(bytes + strlen(CSV_HEADER), "\r\n");
        while (line) {
            uint32_t seq = (uint32_t)strtoul(line, NULL, 10);
            CHECK(seq > last_seq && seq <= terminal_sequence);
            last_seq = seq;
            if (strstr(line, ",phase,") || strstr(line, ",apogee_report,")) {
                CHECK(seen < sizeof events / sizeof *events && strstr(line, events[seen]));
                seen++;
            }
            rows++;
            line = strtok(NULL, "\r\n");
        }
        CHECK(f_close(&file) == FR_OK);
    }
    CHECK(files > 1 && seen == 7 && rows == 384 && last_seq == terminal_sequence);
    CHECK(f_mount(NULL, "0:", 0) == FR_OK);
}
void test_lifecycle(void) {
    app_init();
    CHECK(current_phase() == CALIBRATION && !mark_pad());
    buzzer_service(current_phase());
    CHECK(sounding && pulses == 1);
    tick = 150;
    buzzer_service(current_phase());
    CHECK(!sounding);
    tick = 2999;
    buzzer_service(current_phase());
    CHECK(pulses == 1);
    tick++;
    buzzer_service(current_phase());
    CHECK(pulses == 2);

    Record imu = {.kind = IMU, .value = {0, 0, 0, 0, 0, 0, 2048}};
    for (unsigned i = 0; i < 500; i++) publish(&imu);
    for (unsigned i = 0; i < 3; i++) { tick += 50; pressure(101325); }
    CHECK(calibration_work_begin() && calibration_work_begin());
    CHECK(!mark_pad() && current_phase()==CALIBRATION);
    calibration_work_end();
    CHECK(!mark_pad()); /* Another sensor still owns blocking calibration. */
    calibration_work_end();
    CHECK(mark_pad() && current_phase() == ON_PAD && !recorder_log_drained());
    CHECK(!calibration_work_begin());
    buzzer_service(current_phase());
    tick += 749;
    buzzer_service(current_phase());
    CHECK(pulses == 3 && !sounding);
    tick++;
    buzzer_service(current_phase());
    CHECK(pulses == 4 && sounding);
    Record gnss = {.kind = GNSS};
    gnss.pvt[20] = 3;
    gnss.pvt[21] = 1;
    gnss.pvt[52] = 200;
    flight(&gnss,100,101325,0,9.80665f,0,0);
    flight(&gnss,500,100800,50000,30,-25,-20);
    CHECK(current_phase() == BOOST);
    buzzer_service(current_phase());
    CHECK(!sounding);
    flight(&gnss,800,100800,50000,-2,-15,9);
    CHECK(current_phase() == COAST);
    flight(&gnss,1000,101210,10000,0,3,9);
    Record event;
    CHECK(current_phase() == DESCENT && read_latest(APOGEE_REPORT, &event));
    CHECK(event.phase == APOGEE && event.value[1] == 1 && event.value[4] == 200);
    CHECK(read_latest(PHASE_CHANGE, &event) && event.value[0] == APOGEE && event.phase == DESCENT);
    gnss.pvt[52] = 0;
    word(gnss.pvt+56,0);
    for (unsigned i = 0; i < 24 && current_phase() == DESCENT; i++) {
        tick += 1000;
        for (unsigned b = 0; b < 4; b++) gnss.pvt[b] = (uint8_t)(tick >> (8*b));
        publish(&gnss);
        publish(&imu);
        pressure(101210);
    }
    CHECK(current_phase() == LANDED && read_latest(PHASE_CHANGE, &event));
    uint32_t terminal_sequence = event.sequence;
    buzzer_service(current_phase());
    CHECK(sounding && pulses == 5);
    gnss.pvt[21] = 0;
    publish(&gnss);
    tick += 3500;
    supervisor_once = true;
    if (!setjmp(end_service)) app_supervisor();
    CHECK(read_latest(LAST_LOCATION, &event) && event.phase == LANDED && event.value[6] == 3500);
    CHECK(read_latest(FLIGHT_STATUS, &event) && event.value[0] == LANDED);
    gnss.pvt[21] = 1;
    publish(&imu);
    CHECK(mark_recovered() && !recorder_log_drained());
    buzzer_service(current_phase());
    CHECK(!sounding);
    /* A repeated receiver epoch must retain its original acquisition time and phase. */
    publish(&gnss);
    CHECK(read_latest(GNSS, &event) && event.sequence < terminal_sequence);
    gnss.pvt[0]++;
    publish(&gnss);
    CHECK(read_latest(GNSS, &event) && event.phase == RECOVERED && event.sequence > terminal_sequence);
    if (!setjmp(end_service)) StorageTask(NULL);
    CHECK(!critical && !mutex && sd_errors() == 0);
    CHECK(read_latest(SD_STATUS, &event) && !event.value[0] && event.value[9] == 1 &&
          (uint32_t)event.value[4] == terminal_sequence);
    check_card(terminal_sequence);
}
