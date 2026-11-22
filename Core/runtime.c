#include "runtime.h"
#include "link.h"
#include "storage.h"
#include "phase.h"
#include "diagnostics.h"
#include "boot_clock.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <string.h>

/* Producers and the sole SD consumer copy one fixed record per short critical section. */
enum { BUFFER_RECORDS = 384, EVENT_RESERVE = 7 };
static Record history[BUFFER_RECORDS], latest[KIND_COUNT];
static Record last_fix;
static bool present[KIND_COUNT];
static unsigned head, tail, count;
static BootClock boot_clock;
static uint32_t sequence, log_drops;
static volatile uint32_t generation;
static unsigned calibration_workers;
static uint64_t anchor_utc, anchor_boot;
static Observer observer;
static SemaphoreHandle_t observer_lock;
static volatile Phase phase;
static FlightMotion flight_motion;
static LaunchWindow launch_window;
void submit_flight_motion(FlightMotion *m) {
    launch_sample(&launch_window,m,current_phase()==ON_PAD);
    taskENTER_CRITICAL(); flight_motion=*m; taskEXIT_CRITICAL();
}
static volatile uint32_t heartbeat[TASK_COUNT];
static volatile int device_state[DEV_ADC + 1];

uint64_t uptime_ms(void) {
    taskENTER_CRITICAL();
    uint64_t full = boot_clock_read(&boot_clock, HAL_GetTick());
    taskEXIT_CRITICAL();
    return full;
}
void publish(Record *r) {
    taskENTER_CRITICAL();
    r->uptime_ms = uptime_ms();
    r->utc_ms = anchor_utc ? anchor_utc + (r->uptime_ms - anchor_boot) : 0;
    r->sequence = ++sequence;
    r->phase = phase;
    if (r->kind == GNSS && gnss_fix_3d(r->pvt)) {
        /* Keep the original timestamp when the receiver repeats an epoch. Log every raw packet. */
        if (last_fix.kind != GNSS || read_u32le(r->pvt) != read_u32le(last_fix.pvt))
            last_fix = *r;
        latest[GNSS] = last_fix;
    } else {
        latest[r->kind] = *r;
    }
    present[r->kind] = true;
    bool event = r->kind == PHASE_CHANGE || r->kind == APOGEE_REPORT;
    if (!ATLAS_GROUND && phase != RECOVERED && (phase != LANDED || r->kind == PHASE_CHANGE)) {
        /* Seven one-shot rows from PAD through LANDED, including the apogee report. */
        if (count < (event ? BUFFER_RECORDS : BUFFER_RECORDS - EVENT_RESERVE)) {
            history[head] = *r;
            head = (head + 1) % BUFFER_RECORDS;
            count++;
        } else {
            log_drops++;
        }
    }
    taskEXIT_CRITICAL();
}
bool read_latest(Kind k, Record *r) {
    taskENTER_CRITICAL();
    bool found = present[k];
    if (found) {
        *r = latest[k];
    }
    taskEXIT_CRITICAL();
    return found;
}
bool take_log_record(Record *r) {
    taskENTER_CRITICAL();
    bool available = count != 0;
    if (available) {
        *r = history[tail];
        tail = (tail + 1) % BUFFER_RECORDS;
        count--;
    }
    taskEXIT_CRITICAL();
    return available;
}
bool recorder_log_drained(void) {
    taskENTER_CRITICAL();
    bool done = (phase == LANDED || phase == RECOVERED) && !count;
    taskEXIT_CRITICAL();
    return done;
}
void set_device_status(Device d, int result) {
    if (device_state[d] == result) {
        return;
    }
    device_state[d] = result;
    Record r = {.kind = SENSOR_STATUS, .value = {d, result}};
    publish(&r);
}
void set_objective_time(uint64_t utc, int source, uint32_t id) {
    taskENTER_CRITICAL();
    anchor_boot = uptime_ms();
    anchor_utc = utc;
    Record r = {.kind = CLOCK_SYNC, .value = {source, (int32_t)id}};
    publish(&r);
    taskEXIT_CRITICAL();
}
Phase current_phase(void) {
    return phase;
}
static void publish_phase(Phase next) {
    Record r = {.kind = PHASE_CHANGE, .value = {phase, next}};
    phase = next;
    publish(&r);
}
static void update_phase(void) {
    if (phase == observer.phase) {
        return;
    }
    /* Keep transitions ordered with sensor publication and the final SD queue check. */
    taskENTER_CRITICAL();
    if ((phase==ASCENT || phase==COAST) && observer.phase == DESCENT) {
        publish_phase(APOGEE);
        Record report;
        apogee_report(&report, observer.peak_m, uptime_ms(),
                      present[GNSS] && gnss_fix_3d(latest[GNSS].pvt) ? &last_fix : NULL);
        publish(&report);
    }
    publish_phase(observer.phase);
    taskEXIT_CRITICAL();
}
void publish_pressure(Record *sample) {
    xSemaphoreTake(observer_lock, portMAX_DELAY);
    int32_t pa = sample->value[2];
    Record imu, fix;
    bool have_imu = read_latest(IMU, &imu);
    bool have_fix = read_latest(GNSS, &fix);
    taskENTER_CRITICAL(); observer.motion=flight_motion; taskEXIT_CRITICAL();
    uint64_t now = uptime_ms();
    bool valid = pa >= 10000 && pa <= 120000 && (!observer.have_sample || now > observer.last_ms);
    observer_sample(&observer, now, pa, have_imu ? &imu : NULL, have_fix ? &fix : NULL);
    sample->value[4] = (int32_t)observer.reference_pa;
    sample->value[5] = valid ? (int32_t)(1000.0 * observer.relative_m) : 0;
    sample->value[6] = valid;
    sample->value[7] = valid ? (int32_t)(1000.0f*observer.smooth_baro) : 0;
    /* The observation belongs before any resulting event, including the final landing row. */
    publish(sample);
    update_phase();
    xSemaphoreGive(observer_lock);
}
bool mark_pad(void) {
    xSemaphoreTake(observer_lock, portMAX_DELAY);
    taskENTER_CRITICAL();
    bool ok =
        !calibration_workers && observer.have_sample && uptime_ms() - observer.last_ms <= 1500 && observer_pad(&observer);
    update_phase();
    taskEXIT_CRITICAL();
    xSemaphoreGive(observer_lock);
    return ok;
}
bool set_reference(int32_t pa) {
    if (!pa) {
        Record recent;
        if (!read_latest(PRESSURE, &recent) || !recent.value[6] || uptime_ms() - recent.uptime_ms > 1500) {
            return false;
        }
        pa = recent.value[2];
    }
    xSemaphoreTake(observer_lock, portMAX_DELAY);
    bool ok = observer_zero(&observer, pa);
    xSemaphoreGive(observer_lock);
    return ok;
}
bool mark_recovered(void) {
    xSemaphoreTake(observer_lock, portMAX_DELAY);
    bool ok = observer_recover(&observer);
    update_phase();
    xSemaphoreGive(observer_lock);
    return ok;
}
void request_sensor_setup(void) {
    taskENTER_CRITICAL();
    generation++;
    present[GYRO_BIAS] = false;
    taskEXIT_CRITICAL();
}
uint32_t setup_generation(void) {
    return generation;
}
bool calibration_work_begin(void) {
    taskENTER_CRITICAL();
    bool allowed = phase == CALIBRATION;
    if (allowed) calibration_workers++;
    taskEXIT_CRITICAL();
    return allowed;
}
void calibration_work_end(void) {
    taskENTER_CRITICAL();
    if (calibration_workers) calibration_workers--;
    taskEXIT_CRITICAL();
}
void service_alive(Service s) {
    heartbeat[s] = HAL_GetTick();
}
void RadioTask(void *argument) {
    (void)argument;
    for (;;) {
        service_alive(TASK_LINK);
        link_poll(HAL_GetTick());
        osDelay(2);
    }
}
void app_init(void) {
    observer_init(&observer);
    phase = observer.phase;
    calibration_workers = 0;
    observer_lock = xSemaphoreCreateMutex();
    if (!observer_lock) {
        Error_Handler();
    }
    for (unsigned i = 0; i <= DEV_ADC; i++) {
        device_state[i] = -999;
    }
    for (unsigned i = 0; i < TASK_COUNT; i++) {
        service_alive((Service)i);
    }
    /* Start the capture timebase before the BNO transport uses it. */
    if (HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    serial_begin();
    Record boot = {.kind = BOOT, .value = {1, ATLAS_GROUND}};
    publish(&boot);
}
static void publish_flight_status(void) {
    taskENTER_CRITICAL();
    Record status = {.kind = FLIGHT_STATUS, .value = {phase}};
    publish(&status);
    if (phase == LANDED && last_fix.kind == GNSS) {
        uint64_t age = status.uptime_ms - last_fix.uptime_ms;
        if (age <= INT32_MAX && (last_fix.phase != LANDED || !gnss_fix_3d(latest[GNSS].pvt) ||
                                 age > 2000)) {
            const uint8_t *p = last_fix.pvt;
            Record location = {.kind = LAST_LOCATION, .value = {p[20], 1, p[23],
                (int32_t)read_u32le(p + 28), (int32_t)read_u32le(p + 24),
                (int32_t)read_u32le(p + 36), (int32_t)age}};
            publish(&location);
        }
    }
    taskEXIT_CRITICAL();
}
void app_supervisor(void) {
    uint32_t last_health = 0, last_adc = 0;
    for (;;) {
        uint32_t now = HAL_GetTick();
        bool alive = true;
        for (unsigned i = 0; i < TASK_COUNT; i++) {
            if (now - heartbeat[i] > 12000) {
                alive = false;
            }
        }
        if (alive) {
            HAL_IWDG_Refresh(&hiwdg1);
        }
        if (!ATLAS_GROUND && now - last_adc >= 20) {
            last_adc = now;
            acquire_adc();
        }
        if (!ATLAS_GROUND) buzzer_service(current_phase());
        if (now - last_health >= 1000) {
            last_health = now;
            if (!ATLAS_GROUND) {
                publish_flight_status();
                Record devices = {.kind = DEVICES};
                for (unsigned i = DEV_LSM; i <= DEV_ADC; i++) {
                    devices.value[i - 1] = device_state[i];
                }
                publish(&devices);
                if (current_phase() == CALIBRATION) {
                    const Kind sensors[] = {IMU, HIGH_G, MAGNETIC, PRESSURE, BNO_ROTATION, GNSS};
                    Record checks = {.kind = CALIBRATION_CHECK}, sample;
                    for (unsigned i = 0; i < sizeof sensors / sizeof *sensors; i++) {
                        if (read_latest(sensors[i], &sample))
                            checks.value[i] = calibration_check(&sample, uptime_ms());
                    }
                    publish(&checks);
                }
            }
            Record r = {.kind = HEALTH,
                        .value = {(int32_t)log_drops, (int32_t)sd_errors(), sd_is_open()}};
            transport_health(&r);
            r.value[8] = (int32_t)imu_edges;
            r.value[9] = (int32_t)pps_overruns;
            r.value[10] = (int32_t)gnss_bad;
            publish(&r);
        }
        osDelay(10);
    }
}
void HAL_GPIO_EXTI_Callback(uint16_t pin) {
    if (pin == LSM6_INT1_Pin) {
        motion_irq();
    }
    if (pin == BNO085_H_INTN_Pin) {
        bno_irq();
    }
}
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *timer) {
    if (timer == &htim2 && timer->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        gnss_pps_irq(HAL_TIM_ReadCapturedValue(timer, TIM_CHANNEL_1));
    }
}
