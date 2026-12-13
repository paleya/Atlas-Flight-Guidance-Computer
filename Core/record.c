#include "record.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    const char *name;
    const char *fields[RECORD_WORDS];
} Schema;
/* Schema 1 preserves sensor register/report axes, SH-2 quaternion order and
 * receiver N/E/D components. Desktop body-axis projections use Core/BOARD.md. */
static const Schema schema[KIND_COUNT] = {
    [BOOT] = {"boot", {"schema", "role", "reset_flags", "fin0_pwm", "fin90_pwm",
                       "fin180_pwm", "fin270_pwm", "crown_cw_horn_dir"}},
    [IMU] = {"lsm6", {"temp_raw", "gx_raw", "gy_raw", "gz_raw", "ax_raw", "ay_raw", "az_raw", "sample_us32"}},
    [HIGH_G] = {"adxl375", {"ax_raw", "ay_raw", "az_raw", "read_count", "overrun_reads", "archive_only"}},
    [MAGNETIC] = {"mmc5983", {"mx_raw", "my_raw", "mz_raw", "archive_only"}},
    [MAG_TEMP] = {"mmc_temp", {"temp_raw", "archive_only"}},
    [PRESSURE] = {"ms5611",
                  {"d1", "d2", "pressure_pa", "temp_centi_c", "reference_pa", "relative_mm",
                   "relative_valid", "filtered_mm", "filtered_valid", "pressure_trusted", "tilt_over"}},
    [PRESSURE_PROM] = {"ms5611_prom", {"c0", "c1", "c2", "c3", "c4", "c5", "c6", "c7"}},
    [BNO_ACCEL] = {"bno_accel", {"x_raw", "y_raw", "z_raw", "quality", "sensor_us"}},
    [BNO_GYRO] = {"bno_gyro", {"x_raw", "y_raw", "z_raw", "temp_raw", "quality", "sensor_us"}},
    [BNO_MAG] = {"bno_mag", {"x_raw", "y_raw", "z_raw", "quality", "sensor_us"}},
    [BNO_ROTATION] = {"bno_rotation",
                      {"i_q14", "j_q14", "k_q14", "real_q14", "quality", "accuracy_mrad"}},
    [GNSS] = {"gnss", {NULL}},
    [PPS] = {"pps", {"edge", "capture_us32", "imu_tick"}},
    [ADC_RAW] = {"adc",
                 {"rail3v3", "rail8v4", "rail5v", "vin", "sense_supply", "sense1", "sense2",
                  "sense3", "sense4", "sense5", "vrefint", "die_temp"}},
    [RAILS] = {"rails",
               {"vdda_mv", "rail3v3_mv", "rail8v4_mv", "rail5v_mv", "vin_mv", "sense_supply_mv",
                "sense1_mv", "sense2_mv", "sense3_mv", "sense4_mv", "sense5_mv"}},
    [CONTINUITY] = {"continuity", {"ch1", "ch2", "ch3", "ch4", "ch5"}},
    [RADIO_METRICS] = {"radio",
                       {"local_rssi", "remote_rssi", "txbuf_pct", "noise", "remote_noise",
                        "rxerrors", "fixed"}},
    [HEALTH] = {"health",
                {"log_drops", "sd_errors", "sd_open", "gnss_rx_drops", "radio_rx_drops",
                 "usb_rx_drops", "bad_frames", "radio_tx_drops", "imu_edges", "pps_overruns",
                 "gnss_bad", "usb_tx_drops"}},
    [SENSOR_STATUS] = {"device", {"device_id", "result"}},
    [PHASE_CHANGE] = {"phase", {"previous", "current"}},
    [CLOCK_SYNC] = {"time", {"source", "request"}},
    [DEVICES] = {"devices", {"lsm6", "adxl375", "mmc5983", "ms5611", "bno085", "gnss", "adc"}},
    [NAV_TRACK] = {"nav_track",
                   {"fix", "ok", "sv", "lat_e7", "lon_e7", "msl_mm", "vn_mm_s", "ve_mm_s",
                    "vd_mm_s"}},
    [LOCATION] = {"location", {"fix", "ok", "sv", "lat_e7", "lon_e7", "msl_mm"}},
    [HEIGHT] = {"height", {"relative_mm", "relative_valid"}},
    [GYRO_BIAS] = {"gyro_bias", {"gx_raw", "gy_raw", "gz_raw", "samples"}},
    [ESTIMATED_STATE] = {"estimated_state", {"north_mm", "east_mm", "down_mm", "vn_mm_s", "ve_mm_s", "vd_mm_s", "qw_ppm", "qx_ppm", "qy_ppm", "qz_ppm", "valid", "origin_set"}},
    [ESTIMATOR_STATUS] = {"estimator_status", {"samples", "missed", "aligned", "valid", "replaying", "baro_accepted", "mag_accepted", "gnss_accepted", "rejected", "invalid", "inbox_overruns", "worst_step_us"}},
    [ROLL_CONTROL] = {"roll_control", {"roll_phase", "active", "inhibit", "saturated", "error_urad", "rate_urad_s", "accel_mrad_s2", "moment_uNm", "fin_urad", "integral_urad_s", "model_result", "pwm_timeouts"}},
    [SERVO_OUTPUT] = {"servo_output", {"pwm3_us", "pwm4_us", "pwm5_us", "pwm6_us", "servo3_urad", "servo4_urad", "servo5_urad", "servo6_urad", "target3_urad", "target4_urad", "target5_urad", "target6_urad"}},
    [ESTIMATOR_TIMING] = {"estimator_timing", {"worst_motion_us", "worst_replay_service_us", "faults", "fault_reason", "fault_detail", "fault_samples", "fault_us32", "repairs"}},
    [ESTIMATED_MOTION] = {"estimated_motion", {"pn_mm", "pe_mm", "pd_mm", "vn_mm_s", "ve_mm_s", "vd_mm_s", "an_mm_s2", "ae_mm_s2", "ad_mm_s2", "valid", "sample_us32"}},
    [ESTIMATED_POLAR] = {"estimated_polar", {"p_mm", "p_az_urad", "p_el_urad", "v_mm_s", "v_az_urad", "v_el_urad", "a_mm_s2", "a_az_urad", "a_el_urad", "valid", "sample_us32"}},
    [ESTIMATED_ANGULAR] = {"estimated_angular", {"wx_urad_s", "wy_urad_s", "wz_urad_s", "ax_urad_s2", "ay_urad_s2", "az_urad_s2", "valid", "derivative_valid", "sample_us32"}},
    [PYRO_STATUS] = {"pyro_status", {"armed", "populated_mask", "active_mask", "supply_present", "hardware_fault", "sample_age_ms"}},
    [PYRO_CHANNEL_1] = {"pyro1", {"mode", "altitude_mm", "stage", "attempts", "continuity"}},
    [PYRO_CHANNEL_2] = {"pyro2", {"mode", "altitude_mm", "stage", "attempts", "continuity"}},
    [PYRO_CHANNEL_3] = {"pyro3", {"mode", "altitude_mm", "stage", "attempts", "continuity"}},
    [PYRO_CHANNEL_4] = {"pyro4", {"mode", "altitude_mm", "stage", "attempts", "continuity"}},
    [PYRO_CHANNEL_5] = {"pyro5", {"mode", "altitude_mm", "stage", "attempts", "continuity"}},
    [HIL_STATUS] = {"hil_status", {"enabled", "session", "speed_mm_s", "altitude_msl_mm", "limit_mdeg", "dir3", "dir4", "dir5", "dir6", "lease_ms", "ready", "stop_reason"}},
    [HIL_TELEMETRY] = {"hil_scenario", {"session", "source", "condition", "profile", "demand_mdeg", "sensor_mdeg", "sensor_valid", "fault_active", "param1_mdeg", "param2_ms", "param3_mdeg_s", "base_mdeg"}},
    [SD_STATUS] = {"sd", {"online", "file_no", "file_bytes", "file_rows", "last_seq",
                         "pending_rows", "batch_bytes", "sync_ms", "peak_sync_ms", "finalized"}},
    [APOGEE_REPORT] = {"apogee_report", {"peak_relative_mm", "velocity_valid", "fix_age_ms",
                                         "vn_mm_s", "ve_mm_s", "vd_mm_s", "peak_complete"}},
    [RAIL_CHECK] = {"rail_check", {"rail3v3", "rail8v4", "rail5v", "vin"}},
    [CAMERA_STATUS] = {"camera", {"connected", "features", "desired", "status", "assumed"}},
    [FLIGHT_STATUS] = {"flight_status", {"current", "gnss_fix_ok", "gnss_fix_age_ms", "pressure_trusted", "tilt_over"}},
    [LAST_LOCATION] = {"last_location", {"fix", "ok", "sv", "lat_e7", "lon_e7", "msl_mm", "fix_age_ms"}},
    [CALIBRATION_CHECK] = {"sensor_check", {"lsm6", "adxl375", "mmc5983", "ms5611", "bno085", "gnss"}}};

/* Indexed by stage ID. ID 2 is retired (record.h). */
static const char *const phases[] = {"calibration", "on-pad", "unknown",  "apogee",
                                     "descent",     "landed", "recovered", "boost", "coast"};
const char *phase_name(Phase phase) {
    return (unsigned)phase < sizeof phases / sizeof *phases ? phases[phase] : "unknown";
}
const char *kind_name(Kind k) {
    return (unsigned)k < KIND_COUNT ? schema[k].name : "unknown";
}
uint16_t read_u16le(const uint8_t *p) {
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}
uint32_t read_u32le(const uint8_t *p) {
    return read_u16le(p) | ((uint32_t)read_u16le(p + 2) << 16);
}
bool gnss_fix_3d(const uint8_t p[PVT_BYTES]) {
    int32_t lat = (int32_t)read_u32le(p + 28), lon = (int32_t)read_u32le(p + 24);
    return (p[20] == 3 || p[20] == 4) && (p[21] & 1) && !(p[78] & 1) &&
           read_u32le(p) < 604800000u && lat >= -900000000 && lat <= 900000000 &&
           lon >= -1800000000 && lon <= 1800000000;
}

size_t record_csv(const Record *r, char *out, size_t cap) {
    if (!r || !out || !cap || (unsigned)r->kind >= KIND_COUNT) {
        return 0;
    }
    char utc[24] = "";
    if (r->utc_ms) {
        snprintf(utc, sizeof utc, "%" PRIu64, r->utc_ms);
    }
    int n = snprintf(out, cap, "%" PRIu32 ",%" PRIu64 ",%s,%s,%s,", r->sequence, r->uptime_ms, utc,
                     phase_name(r->phase), kind_name(r->kind));
    if (n < 0 || (size_t)n >= cap) {
        return 0;
    }
    size_t used = (size_t)n;
    if (r->kind == GNSS) {
        const uint8_t *p = r->pvt;
        n = snprintf(out + used, cap - used,
                     "fix=%u ok=%u sv=%u lat_e7=%" PRId32 " lon_e7=%" PRId32 " msl_mm=%" PRId32
                     " vn_mm_s=%" PRId32 " ve_mm_s=%" PRId32 " vd_mm_s=%" PRId32 " pvt_hex=",
                     p[20], (unsigned)gnss_fix_3d(p), p[23], (int32_t)read_u32le(p + 28),
                     (int32_t)read_u32le(p + 24), (int32_t)read_u32le(p + 36),
                     (int32_t)read_u32le(p + 48), (int32_t)read_u32le(p + 52),
                     (int32_t)read_u32le(p + 56));
        if (n < 0 || (size_t)n >= cap - used) {
            return 0;
        }
        used += (size_t)n;
        if (cap - used < 2 * PVT_BYTES + 1) {
            return 0;
        }
        const char hex[] = "0123456789abcdef";
        for (size_t i = 0; i < PVT_BYTES; i++) {
            out[used++] = hex[p[i] >> 4];
            out[used++] = hex[p[i] & 15];
        }
        out[used] = '\0';
    } else {
        for (size_t i = 0; i < RECORD_WORDS && schema[r->kind].fields[i]; i++) {
            const char *field = schema[r->kind].fields[i];
            if (r->kind == PPS || r->kind == HEALTH || r->kind == SD_STATUS ||
                r->kind == ESTIMATOR_STATUS || r->kind == ESTIMATOR_TIMING ||
                (r->kind == ROLL_CONTROL && i == 11) ||
                strcmp(field, "sensor_us") == 0 || strcmp(field, "sample_us32") == 0 ||
                (r->kind == HIGH_G && (i == 3 || i == 4))) {
                n = snprintf(out + used, cap - used, "%s%s=%" PRIu32, i ? " " : "", field,
                             (uint32_t)r->value[i]);
            } else {
                n = snprintf(out + used, cap - used, "%s%s=%" PRId32, i ? " " : "", field,
                             r->value[i]);
            }
            if (n < 0 || (size_t)n >= cap - used) {
                return 0;
            }
            used += (size_t)n;
        }
    }
    return used;
}
