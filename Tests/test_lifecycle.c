/* Run the production recorder, sounder and SD writer on the test's memory-backed FAT volume. */
#include "runtime.h"
#include "storage.h"
#include "ff.h"
#include "semphr.h"
#include <inttypes.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "lifecycle line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
static uint32_t tick;
static int critical, mutex, pulses;
static bool sounding;
static unsigned delays, idle, watchdog_refreshes;
static jmp_buf end_service;
static bool supervisor_once;
static bool writing_outage_log, late_sample;
static uint32_t storage_started;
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
void HAL_IWDG_Refresh(IWDG_HandleTypeDef *w) { CHECK(w == &hiwdg1); watchdog_refreshes++; }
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
    if (writing_outage_log) {
        uint32_t elapsed = tick - storage_started;
        if (elapsed >= 350 && !late_sample) {
            Record sample = {.kind = HIGH_G, .value = {321, 2, 3, 4, 0, 1}};
            publish(&sample);
            late_sample = true;
        }
        if (elapsed >= 700) longjmp(end_service, 1);
    }
    if (ms == 100 && recorder_log_drained() && !sd_is_open() && ++idle == 3)
        longjmp(end_service, 1);
}

static void pressure(int32_t pa) {
    Record sample = {.kind = PRESSURE, .value = {0, 0, pa}};
    publish_pressure(&sample);
}
static int32_t check_pressure_row(int32_t pa, bool raw_valid, bool filtered_valid) {
    pressure(pa);
    Record row;
    char csv[LINE_CAPACITY];
    CHECK(read_latest(PRESSURE, &row));
    if (row.value[6] != raw_valid || row.value[8] != filtered_valid)
        fprintf(stderr,"pressure at %u: raw=%d filtered=%d expected=%d/%d\n",tick,row.value[6],row.value[8],raw_valid,filtered_valid);
    CHECK(row.value[6] == raw_valid && row.value[8] == filtered_valid);
    /* Rejected duplicate timestamps must not inherit the previous sample's
       physical trust into the asynchronous estimator mailbox. */
    if (!raw_valid) CHECK(row.value[9] == 0);
    CHECK(record_csv(&row, csv, sizeof csv) > 0);
    CHECK(strstr(csv, filtered_valid ? " filtered_valid=1" : " filtered_valid=0") != NULL);
    return row.value[7];
}
static void pressure_archive(void) {
    CHECK(check_pressure_row(101325, true, false) == 0);
    tick++;
    CHECK(check_pressure_row(101225, true, false) == 0);
    tick++;
    int32_t last_height = check_pressure_row(101225, true, true);
    CHECK(last_height > 0);
    tick += 1501;
    CHECK(check_pressure_row(101325, true, false) == last_height);
    /* A data gap now quarantines pressure until one continuous second of
       low-speed evidence, followed by three newly accepted median samples. */
    for (unsigned i=0;i<52;i++) {
        tick+=20;
        CHECK(check_pressure_row(101325, true, false) == last_height);
    }
    tick+=20;
    CHECK(check_pressure_row(101325, true, true) == 0);
    CHECK(check_pressure_row(101325, false, false) == 0); /* Duplicate sample time. */
    tick++;
    CHECK(check_pressure_row(9999, false, false) == 0);
}
static void word(uint8_t *p,int32_t value) {
    for (unsigned b=0;b<4;b++) p[b]=(uint8_t)((uint32_t)value>>(8*b));
}

void test_runtime_resilience(void) {
    app_set_reset_flags(0xa5000000u);
    app_init();
    Record boot, row;
    CHECK(read_latest(BOOT, &boot) && (uint32_t)boot.value[2] == 0xa5000000u);
    char boot_csv[LINE_CAPACITY];
    CHECK(record_csv(&boot, boot_csv, sizeof boot_csv) &&
          strstr(boot_csv, "fin0_pwm=3 fin90_pwm=4 fin180_pwm=5 fin270_pwm=6 crown_cw_horn_dir=1"));
    CHECK(!read_latest((Kind)-1, &row) && !read_latest(KIND_COUNT, &row));
    CHECK(!read_latest(BOOT, NULL) && !take_log_record(NULL));
    publish(NULL); publish_pressure(NULL); submit_flight_motion(NULL);
    row = (Record){.kind = (Kind)-1}; publish(&row);
    row.kind = KIND_COUNT; publish(&row);
    set_device_status((Device)-1, 0); set_device_status(DEV_ADC + 1, 0);
    service_alive((Service)-1); service_alive(TASK_COUNT);
    row = (Record){.kind = IMU}; publish(&row);
    CHECK(row.sequence == boot.sequence + 1);

    Record gps = {.kind = GNSS}; gps.pvt[20] = 3; gps.pvt[21] = 1;
    tick = 100; word(gps.pvt, 604799800); publish(&gps);
    tick = 500; word(gps.pvt, 200); publish(&gps); /* Genuine week wrap. */
    CHECK(read_latest(GNSS, &row) && row.uptime_ms == 500);
    tick = 600; word(gps.pvt, 100); publish(&gps); /* Backward epoch. */
    tick = 700; word(gps.pvt, 200); publish(&gps); /* Replay latest. */
    CHECK(read_latest(GNSS, &row) && row.uptime_ms == 500 && read_u32le(row.pvt) == 200);
    tick = 800; word(gps.pvt, 300); publish(&gps);
    CHECK(read_latest(GNSS, &row) && row.uptime_ms == 800);

    for (unsigned i = 0; i < TASK_COUNT; i++) service_alive((Service)i);
    unsigned refreshed = watchdog_refreshes;
    tick += 12001;
    for (unsigned i = 1; i < TASK_COUNT; i++) service_alive((Service)i);
    supervisor_once = true;
    if (!setjmp(end_service)) app_supervisor();
    CHECK(watchdog_refreshes == refreshed); /* One stuck task withholds the watchdog. */
    service_alive(TASK_MOTION);
    supervisor_once = true;
    if (!setjmp(end_service)) app_supervisor();
    CHECK(watchdog_refreshes == refreshed + 1);
}

static void check_fix_status(uint32_t now, int packet_ok, int32_t fix_age) {
    tick = now;
    /* All service loops are running even when some instruments return no data. */
    for (unsigned i = 0; i < TASK_COUNT; i++) service_alive((Service)i);
    unsigned previous = watchdog_refreshes;
    supervisor_once = true;
    if (!setjmp(end_service)) app_supervisor();
    CHECK(watchdog_refreshes == previous + 1);
    Record row;
    CHECK(read_latest(FLIGHT_STATUS, &row) && row.uptime_ms == uptime_ms() - 10);
    CHECK(row.value[1] == packet_ok && row.value[2] == fix_age);
    char csv[LINE_CAPACITY], expected[80];
    snprintf(expected, sizeof expected, "gnss_fix_ok=%d gnss_fix_age_ms=%" PRId32, packet_ok, fix_age);
    CHECK(record_csv(&row, csv, sizeof csv) && strstr(csv, expected));
}

void test_outage_status(void) {
    app_init();
    for (unsigned i = 0; i < 3; i++) { tick += 20; pressure(101325); }
    CHECK(mark_pad());
    check_fix_status(1500, -1, -1);
    Record gps = {.kind = GNSS};
    publish(&gps);
    check_fix_status(2500, 0, -1);
    tick = UINT32_MAX - 2500;
    gps.pvt[20] = 3;
    gps.pvt[21] = 1;
    publish(&gps);
    check_fix_status(tick, 1, 0);
    /* Same receiver epoch after tick wrap cannot make the coordinates fresh. */
    tick = 2499;
    publish(&gps);
    check_fix_status(tick, 1, 5000);
    gps.pvt[21] = 0;
    publish(&gps);
    check_fix_status(3499, 0, 6000);
    check_fix_status(20000, 0, 22501);
    check_fix_status(UINT32_C(2147483648), 0, INT32_MAX);
    gps.pvt[21] = 1;
    word(gps.pvt, 1000);
    publish(&gps);
    check_fix_status(tick, 1, 0);
    gps.pvt[21] = 0;
    publish(&gps);
    Record invalid = {.kind = ESTIMATOR_STATUS, .value = {72, 1, 1, 0}};
    publish(&invalid);
    storage_started = tick;
    writing_outage_log = true;
    if (!setjmp(end_service)) StorageTask(NULL);
    CHECK(current_phase() == ON_PAD && late_sample && sd_is_open() && !sd_errors());

    /* Remount without the landing/close path. Only data visible on the FAT image counts. */
    FATFS volume;
    CHECK(f_mount(&volume, "0:", 1) == FR_OK);
    unsigned statuses = 0, packets = 0, healthy_raw = 0, estimator_faults = 0;
    for (unsigned segment = 0; ; segment++) {
        char path[24];
        snprintf(path, sizeof path, "0:A%07u.CSV", segment);
        FIL file;
        FRESULT opened = f_open(&file, path, FA_READ);
        if (opened == FR_NO_FILE) break;
        CHECK(opened == FR_OK);
        char bytes[9001]; /* Test build limits each FAT segment to 9000 bytes. */
        UINT n;
        CHECK(f_read(&file, bytes, sizeof bytes - 1, &n) == FR_OK && f_eof(&file));
        bytes[n] = 0;
        for (char *row = strtok(bytes, "\r\n"); row; row = strtok(NULL, "\r\n")) {
            if (strstr(row, ",flight_status,")) statuses++;
            if (strstr(row, ",gnss,")) packets++;
            if (strstr(row, ",on-pad,adxl375,ax_raw=321") && strstr(row, "archive_only=1")) healthy_raw++;
            if (strstr(row, ",estimator_status,samples=72 missed=1 aligned=1 valid=0")) estimator_faults++;
        }
        CHECK(f_close(&file) == FR_OK);
    }
    CHECK(statuses == 8 && packets == 6 && healthy_raw == 1 && estimator_faults == 1);
    CHECK(f_mount(NULL, "0:", 0) == FR_OK);
}
static float flight_height;
static int32_t flight_pressure(void) {
    return (int32_t)lround(101325.0*pow(1.0-flight_height/44330.0,1.0/0.19029496));
}
static void flight(Record *gnss,unsigned duration,float axial,float vd,float ad) {
    for (unsigned n=0;n<duration;n++) {
        tick++;
        flight_height-=vd*0.001f;
        FlightMotion m={.time_ms=tick,.valid=true,.axial_force=axial,.nose_down=-1,
                        .velocity={0,0,vd},.acceleration={0,0,ad}};
        submit_flight_motion(&m);
        if (n%20==19) {
            word(gnss->pvt,tick); word(gnss->pvt+36,(int32_t)lroundf(flight_height*1000));
            word(gnss->pvt+56,(int32_t)(vd*1000));
            publish(gnss); pressure(flight_pressure());
        }
    }
}
static void pressure_outage_apogee(void) {
    /* Exercise the real supervisor path, not observer_sample directly. */
    tick+=10000; app_init(); flight_height=0;
    for (unsigned n=0;n<60;n++) { tick+=20; pressure(101325); }
    CHECK(mark_pad());
    Record gps={.kind=GNSS}; gps.pvt[20]=3; gps.pvt[21]=1;
    word(gps.pvt+40,500); word(gps.pvt+44,500); word(gps.pvt+68,100);
    flight(&gps,1200,9.80665f,0,0);
    flight(&gps,500,30,-25,-20);
    CHECK(current_phase()==BOOST);
    flight(&gps,800,-2,-15,9);
    CHECK(current_phase()==COAST);
    FlightMotion motion={.valid=true,.nose_down=-1,.rate_norm=30,
        .velocity={350,0,-10},.acceleration={0,0,9}};
    tick+=20; motion.time_ms=tick; submit_flight_motion(&motion);
    int32_t peak_mm=(int32_t)lroundf((flight_height+0.2f)*1000);
    word(gps.pvt,tick); word(gps.pvt+36,peak_mm); word(gps.pvt+48,350000); word(gps.pvt+56,-10000);
    publish(&gps); pressure(90000); /* Quarantined pressure must not set the peak. */
    Record original; CHECK(read_latest(PRESSURE,&original));
    CHECK(original.value[6] && !original.value[8] && !original.value[9]);
    unsigned began=tick,last_fix=tick;
    motion.velocity[2]=4;
    for (unsigned n=0;n<140 && current_phase()==COAST;n++) {
        tick+=20; motion.time_ms=tick; submit_flight_motion(&motion);
        if (tick-last_fix>=100) {
            last_fix=tick; word(gps.pvt,tick); word(gps.pvt+36,peak_mm-(int32_t)(tick-began)*4);
            word(gps.pvt+56,4000); publish(&gps);
        }
        for (unsigned i=0;i<TASK_COUNT;i++) service_alive((Service)i);
        supervisor_once=true;
        if (!setjmp(end_service)) app_supervisor();
    }
    Record cached,event,transition;
    CHECK(current_phase()==DESCENT && read_latest(PRESSURE,&cached));
    CHECK(cached.sequence==original.sequence && cached.uptime_ms==original.uptime_ms);
    CHECK(read_latest(APOGEE_REPORT,&event) && event.phase==APOGEE && !event.value[6]);
    CHECK(read_latest(PHASE_CHANGE,&transition) && transition.phase==DESCENT && transition.value[0]==APOGEE);
    CHECK(transition.sequence==event.sequence+1);
    CHECK(!critical && !mutex);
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

    pressure_archive();
    Record imu = {.kind = IMU, .value = {0, 0, 0, 0, 0, 0, 2048}};
    for (unsigned i = 0; i < 500; i++) publish(&imu);
    for (unsigned i = 0; i < 60; i++) { tick += 20; pressure(101325); }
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
    word(gnss.pvt+40,500); word(gnss.pvt+44,500); word(gnss.pvt+68,100);
    gnss.pvt[52] = 200;
    flight_height=0;
    flight(&gnss,1200,9.80665f,0,0);
    flight(&gnss,500,30,-25,-20);
    CHECK(current_phase() == BOOST);
    buzzer_service(current_phase());
    CHECK(!sounding);
    flight(&gnss,800,-2,-15,9);
    CHECK(current_phase() == COAST);
    flight(&gnss,2200,0,5,9);
    Record event;
    CHECK(current_phase() == DESCENT && read_latest(APOGEE_REPORT, &event));
    CHECK(event.phase == APOGEE && event.value[1] == 1 && event.value[4] == 200);
    CHECK(read_latest(PHASE_CHANGE, &event) && event.value[0] == APOGEE && event.phase == DESCENT);
    gnss.pvt[52] = 0;
    word(gnss.pvt+56,0);
    for (unsigned i = 0; i < 1200 && current_phase() == DESCENT; i++) {
        tick += 20;
        for (unsigned b = 0; b < 4; b++) gnss.pvt[b] = (uint8_t)(tick >> (8*b));
        publish(&gnss);
        publish(&imu);
        pressure(flight_pressure());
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
    pressure_outage_apogee();
}
