#include "devices.h"
#include "atlas_bno085.h"
#include <math.h>

static AtlasBno085 hub;
static uint32_t last_report_ms[4];
void bno_irq(void) {
    AtlasBno085_OnInterrupt(&hub);
}

static void receive_report(void *context, const sh2_SensorValue_t *s) {
    (void)context;
    Record r = {0};
    switch (s->sensorId) {
    case SH2_RAW_ACCELEROMETER: {
        const sh2_RawAccelerometer_t *v = &s->un.rawAccelerometer;
        r = (Record){.kind = BNO_ACCEL,
                     .value = {v->x, v->y, v->z, s->status & 3, (int32_t)v->timestamp}};
        break;
    }
    case SH2_RAW_GYROSCOPE: {
        const sh2_RawGyroscope_t *v = &s->un.rawGyroscope;
        r = (Record){
            .kind = BNO_GYRO,
            .value = {v->x, v->y, v->z, v->temperature, s->status & 3, (int32_t)v->timestamp}};
        break;
    }
    case SH2_RAW_MAGNETOMETER: {
        const sh2_RawMagnetometer_t *v = &s->un.rawMagnetometer;
        r = (Record){.kind = BNO_MAG,
                     .value = {v->x, v->y, v->z, s->status & 3, (int32_t)v->timestamp}};
        break;
    }
    case SH2_ROTATION_VECTOR: {
        const sh2_RotationVectorWAcc_t *q = &s->un.rotationVector;
        r = (Record){.kind = BNO_ROTATION,
                     .value = {lrintf(q->i * 16384), lrintf(q->j * 16384), lrintf(q->k * 16384),
                               lrintf(q->real * 16384), s->status & 3, lrintf(q->accuracy * 1000)}};
        break;
    }
    default:
        return;
    }
    last_report_ms[r.kind - BNO_ACCEL] = HAL_GetTick();
    publish(&r);
}

int bno_start(void) {
    AtlasBno085_Deinit(&hub);
    AtlasStatus result = AtlasBno085_Init(&hub, &hi2c1, &htim2, receive_report, NULL);
    const sh2_SensorId_t ids[] = {SH2_RAW_ACCELEROMETER, SH2_RAW_GYROSCOPE, SH2_RAW_MAGNETOMETER,
                                  SH2_ROTATION_VECTOR};
    for (unsigned i = 0; result == ATLAS_OK && i < sizeof(ids) / sizeof(*ids); i++) {
        result = AtlasBno085_EnableReport(&hub, ids[i], 50000, 0);
    }
    for (unsigned i = 0; i < 4; i++) last_report_ms[i] = HAL_GetTick();
    if (result != ATLAS_OK) {
        AtlasBno085_Deinit(&hub);
    }
    return result;
}
int bno_poll(void) {
    AtlasStatus result = AtlasBno085_Service(&hub);
    if (result == ATLAS_OK) {
        for (unsigned i = 0; i < 4; i++) {
            if (HAL_GetTick() - last_report_ms[i] >= 1000u) {
                result = ATLAS_ERROR_TIMEOUT;
                break;
            }
        }
    }
    if (result != ATLAS_OK) AtlasBno085_Deinit(&hub);
    return result;
}
