#include "record.h"
#include "boot_clock.h"
#include "phase.h"
#include "rail_check.h"
#include "diagnostics.h"
#include "commands.h"
#include "frame.h"
#include "radio_status.h"
#include "ubx.h"
#include "ms5611_math.h"
#include "stationary.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "line %d: %s\n", __LINE__, #x);                                        \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)

static void transport(void) {
    FrameReader r = {0};
    char line[256];
    CHECK(frame_crc("123456789", 9) == 0x29b1);
    size_t n = frame_encode("C1,7,BEEP,4800,120", line, sizeof line);
    CHECK(n > 0);
    const char *got = NULL;
    for (size_t i = 0; i < n; i++) {
        got = frame_read(&r, line[i]);
    }
    CHECK(got && !strcmp(got, "C1,7,BEEP,4800,120"));
    line[4] ^= 1;
    for (size_t i = 0; i < n; i++) {
        CHECK(!frame_read(&r, line[i]));
    }
    CHECK(r.errors == 1);
    Command c;
    CHECK(command_parse("C1,7,BEEP,4800,120", &c) && c.duration == 120);
    CHECK(command_parse("C1,7,CAM,STOP", &c) && c.action == CMD_CAMERA);
    CHECK(!command_parse("C1,7,CAM,STOP,extra", &c));
    CHECK(command_parse("C1,1,TIME,1795200000123", &c) && c.value == 1795200000123ULL);
    CHECK(!command_parse("C1,1,TIME,184467440737095516150000", &c));
    CHECK(!command_parse("C1,1,PAD,extra", &c));
    CHECK(!command_parse("C1,1,BEEP,10000,0", &c));
    CHECK(!command_parse("C1,0,SETUP", &c));
    CHECK(command_parse("C1,8,INITIAL,-1000,0,1,0,-100,0",&c) && c.args[0]==-1000 && c.args[4]==-100);
    CHECK(!command_parse("C1,8,INITIAL,0,0,0,0,0,500001",&c));
    CHECK(command_parse("C1,9,PYRO_CFG,5,2,200000",&c) && c.args[0]==2);
    CHECK(!command_parse("C1,9,PYRO_CFG,0,2,1000",&c));
    CHECK(!command_parse("C1,9,SERVO,6,30001,2000",&c));
    CHECK(!command_parse("C1,9,SERVO,6,0,2001",&c));
    CHECK(command_parse("C1,10,HIL_START,200000,700000,10000,1,-1,1,-1",&c) &&
        c.action==CMD_HIL_START && c.value==200000 && c.args[0]==700000 && c.args[5]==-1);
    CHECK(command_parse("C1,11,HIL_SET,10,100000,900000",&c) && c.value==10 && c.args[0]==100000);
    CHECK(command_parse("C1,12,HIL_REF,10",&c) && c.action==CMD_HIL_REFERENCE);
    CHECK(command_parse("C1,13,HIL_PING,10",&c) && c.action==CMD_HIL_KEEPALIVE);
    CHECK(command_parse("C1,14,HIL_STOP",&c) && c.action==CMD_HIL_STOP);
    const char *invalid[]={"C1,1,HIL_START,200000,700000,10000,1,0,1,1",
        "C1,1,HIL_START,200000,700000,30001,1,1,1,1","C1,1,HIL_START,320001,700000,1000,1,1,1,1",
        "C1,1,HIL_START,200000,700000,0,1,1,1,1","C1,1,HIL_SET,0,100000,900000",
        "C1,1,HIL_SET,10,200000,2200001","C1,1,HIL_REF,10,1","C1,1,HIL_PING,2147483648","C1,1,HIL_STOP,1"};
    for (unsigned i=0;i<sizeof invalid/sizeof *invalid;i++) CHECK(!command_parse(invalid[i],&c));
}
static void sensors(void) {
    GyroCalibration window = {0};
    int32_t gyro[3] = {2, -1, 3}, accel[3] = {0, 0, 2048}, bias[3] = {0};
    for (int i = 0; i < 95; i++) {
        CHECK(!stationary_sample(&window, gyro, accel, bias));
    }
    CHECK(stationary_sample(&window, gyro, accel, bias) && bias[0] == 2 && bias[1] == -1);
    accel[2] = 0;
    CHECK(!stationary_sample(&window, gyro, accel, bias) && window.n == 0);
    uint16_t c[] = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0};
    int32_t pa, t;
    CHECK(ms_prom_valid(c));
    CHECK(ms_compensate(c, 9085466, 8569150, &pa, &t));
    CHECK(pa == 100009 && t == 2007);
    c[1] ^= 2;
    CHECK(!ms_prom_valid(c));
    CHECK(!ms_compensate(c, 0, 0, &pa, &t));
    Record bench = {.kind = BNO_ROTATION, .value = {0, 0, 0, 16384, 2}};
    CHECK(calibration_check(&bench, 50) == CHECK_PLAUSIBLE);
    bench.value[4] = 0;
    CHECK(calibration_check(&bench, 50) == CHECK_READING);
    CHECK(calibration_check(&bench, 3000) == CHECK_WAITING);
    uint8_t m[PVT_BYTES + 8] = {0xb5, 0x62, 1, 7, PVT_BYTES, 0};
    m[26] = 3;
    m[27] = 1;
    uint8_t a = 0, b = 0;
    for (unsigned i = 2; i < sizeof m - 2; i++) {
        a += m[i];
        b += a;
    }
    m[sizeof m - 2] = a;
    m[sizeof m - 1] = b;
    UbxReader p = {0};
    unsigned fixes = 0;
    for (size_t i = 0; i < sizeof m; i++) {
        fixes += ubx_read(&p, m[i]);
    }
    CHECK(fixes == 1 && gnss_fix_3d(p.data));
    m[10] ^= 1;
    for (size_t i = 0; i < sizeof m; i++) {
        CHECK(!ubx_read(&p, m[i]));
    }
    CHECK(p.bad == 1);
    uint8_t cmd[UBX_CONFIG_CAPACITY];
    size_t configuration_bytes=ubx_enable_pvt(cmd);
    CHECK(configuration_bytes<=sizeof cmd && configuration_bytes>22);
    CHECK(read_u16le(cmd+4)+8u==configuration_bytes);
    a=b=0;
    for (size_t i=2;i<configuration_bytes-2;i++) { a+=cmd[i]; b+=a; }
    CHECK(cmd[configuration_bytes-2]==a && cmd[configuration_bytes-1]==b);
    bool rate=false, north_clock=false, rising=false, nmea_off=false, airborne=false;
    for (size_t i=10;i<configuration_bytes-2;) {
        uint32_t key=read_u32le(cmd+i); i+=4;
        unsigned type=key>>28;
        unsigned bytes=type<=2 ? 1 : type==3 ? 2 : 4;
        CHECK(i+bytes<=configuration_bytes-2);
        if (key==0x30210001u) rate=read_u16le(cmd+i)==100;
        if (key==0x2005000cu) north_clock=cmd[i]==1;
        if (key==0x1005000bu) rising=cmd[i]==1;
        if (key==0x10740002u) nmea_off=cmd[i]==0;
        if (key==0x20110021u) airborne=cmd[i]==8;
        i+=bytes;
    }
    CHECK(rate && north_clock && rising && nmea_off && airborne);
}
static void put32(uint8_t *dest, uint32_t v) {
    for (unsigned i = 0; i < 4; i++) dest[i] = (uint8_t)(v >> (8*i));
}
static void observations(void) {
    Observer o;
    observer_init(&o);
    CHECK(o.phase == CALIBRATION && !observer_recover(&o));
    CHECK(!observer_pad(&o));
    observer_sample(&o, 5, 98000, NULL, NULL);
    for (unsigned i = 1; i <= 4; i++)
        observer_sample(&o, i*20, 101325, NULL, NULL);
    CHECK(observer_pad(&o));
    CHECK(o.reference_pa == 101325 && !observer_zero(&o, 101310));
    observer_sample(&o, 90, 95100, NULL, NULL);
    for (unsigned i = 100; i <= 140; i += 10)
        observer_sample(&o, i, 101325, NULL, NULL);
    CHECK(o.phase == ON_PAD);
    for (unsigned i = 0; i < 6; i++)
        observer_sample(&o, 200 + i * 100, 100800, NULL, NULL);
    CHECK(o.phase == ON_PAD); /* Pressure alone must never declare launch. */
    double peak=45.0;
    o.phase=DESCENT; o.peak_m=peak; /* Landing fixtures; full transitions tested separately. */
    o.have_pad_gnss=true; o.pad_gnss_m=0; o.pad_gnss_accuracy=0.5f; o.pad_baro_m=0;
    CHECK(!observer_recover(&o));
    Record imu = {.kind = IMU, .value = {0, 0, 0, 0, 0, 0, 2048}};
    Record fix = {.kind = GNSS}, report;
    fix.pvt[20] = 3;
    fix.pvt[21] = 1;
    put32(fix.pvt+40,500); put32(fix.pvt+44,500); put32(fix.pvt+68,100);
    put32(fix.pvt + 48, 9000);
    fix.uptime_ms = 1700;
    apogee_report(&report, peak, 2000, &fix);
    CHECK(report.kind == APOGEE_REPORT && report.value[0] > 40000 && report.value[1] &&
          report.value[2] == 300 && report.value[3] == 9000);
    apogee_report(&report, peak, 5000, &fix);
    CHECK(!report.value[1] && report.value[2] == -1);
    put32(fix.pvt + 48, 0);
    for (unsigned t = 3000; t <= 140000; t += 20) {
        imu.uptime_ms = fix.uptime_ms = t;
        /* Fix loss, frozen epochs, rotation, drift and a stale IMU all veto landing. */
        fix.pvt[21] = t < 27000 ? 0 : 1;
        if (t >= 53000) put32(fix.pvt, t);
        imu.value[1] = t >= 53000 && t < 78000 ? 300 : 0; /* Above the landed stillness limit of 150 counts (phase.c). */
        put32(fix.pvt + 28, t >= 78000 && t < 105000 ? t * 2 : 0);
        if (t == 119000) imu.uptime_ms -= 1000;
        observer_sample(&o, t, 101210, &imu, &fix);
        if (t < 139020) CHECK(o.phase == DESCENT);
    }
    CHECK(o.phase == LANDED && observer_recover(&o) && !observer_pad(&o));
    CHECK(!observer_recover(&o) && o.phase == RECOVERED);
}
static void rails(void) {
    RailWindow window = {0};
    Record r = {.kind = RAILS, .value = {3300, 3200, 8500, 4900, 17000}}, result;
    for (unsigned i = 0; i < 3; i++) {
        r.uptime_ms = 200 * i;
        check_rails(&window, &r, &result);
        for (unsigned j = 0; j < 4; j++)
            CHECK(result.value[j] == (i == 2 ? RAIL_IN_RANGE : RAIL_UNKNOWN));
    }
    r.value[1] = 3400; r.value[2] = 8300; r.value[3] = 5100; r.value[4] = 14000;
    r.uptime_ms += 100;
    check_rails(&window, &r, &result);
    for (unsigned j = 0; j < 4; j++) CHECK(result.value[j] == RAIL_IN_RANGE);
    r.value[1] = 3401; r.value[2] = 8299; r.value[3] = -1; r.value[4] = 13999;
    for (unsigned i = 3; i < 6; i++) {
        r.uptime_ms = 200 * i;
        check_rails(&window, &r, &result);
    }
    CHECK(result.value[0] == RAIL_HIGH && result.value[1] == RAIL_LOW &&
          result.value[2] == RAIL_UNKNOWN && result.value[3] == RAIL_LOW);
    r.uptime_ms += 1000;
    check_rails(&window, &r, &result);
    CHECK(result.value[0] == RAIL_UNKNOWN && result.value[1] == RAIL_UNKNOWN);
}
int main(void) {
    transport();
    sensors();
    observations();
    rails();
    BootClock clock = {0};
    CHECK(boot_clock_read(&clock, 0xfffffffe) == 4294967294ULL);
    CHECK(boot_clock_read(&clock, 2) == 4294967298ULL);
    ModemStatusReader modem = {0};
    bool ready = false;
    int32_t fields[7];
    /* Known MAVLink v1 RADIO_STATUS frame with all fields set, including both uint16 counters. */
    uint8_t packet[] = {0xfe, 9,   1,   1,  1,  109, 0x34, 0x12, 0x78,
                        0x56, 160, 150, 90, 22, 21,  0xd3, 0x85};
    for (unsigned i = 0; i < sizeof packet; i++) {
        CHECK(modem_byte(&modem, packet[i], &ready, fields));
    }
    CHECK(ready && fields[0] == 160 && fields[5] == 0x1234 && fields[6] == 0x5678);
    packet[12] ^= 1;
    for (unsigned i = 0; i < sizeof packet; i++) {
        CHECK(modem_byte(&modem, packet[i], &ready, fields));
    }
    CHECK(!ready);
    char row[LINE_CAPACITY];
    Record r = {.kind = IMU, .sequence = 5, .uptime_ms = 4294967312ULL,
                .value = {9, -11, 22, -33, 44, -55, 66}};
    CHECK(record_csv(&r, row, sizeof row) > 0 && strstr(row, "5,4294967312,,calibration,lsm6,"));
    CHECK(strstr(row, "gx_raw=-11 gy_raw=22 gz_raw=-33 ax_raw=44 ay_raw=-55 az_raw=66"));
    r.utc_ms = 1795200000123ULL;
    CHECK(record_csv(&r, row, sizeof row) > 0 && strstr(row, "1795200000123"));
    CHECK(!record_csv(&r, row, 5));
    r = (Record){.kind = BNO_ROTATION, .value = {1, -2, 3, 16000, 2, 90}};
    CHECK(record_csv(&r, row, sizeof row) && strstr(row, "i_q14=1 j_q14=-2 k_q14=3 real_q14=16000"));
    r = (Record){.kind = SD_STATUS, .value = {1, 4, -1, 100, -1}};
    CHECK(record_csv(&r, row, sizeof row) && strstr(row, "file_bytes=4294967295") &&
          strstr(row, "last_seq=4294967295"));
    r = (Record){.kind = ESTIMATOR_STATUS, .value = {INT32_MIN, -1, 1, 1, 0}};
    CHECK(record_csv(&r, row, sizeof row) && strstr(row, "samples=2147483648 missed=4294967295 aligned=1"));
    r = (Record){.kind = ESTIMATOR_TIMING, .value = {INT32_MIN, -1}};
    CHECK(record_csv(&r, row, sizeof row) && strstr(row, "worst_motion_us=2147483648 worst_replay_service_us=4294967295"));
    r = (Record){.kind = ROLL_CONTROL};
    r.value[4] = -75;
    r.value[11] = -1;
    CHECK(record_csv(&r, row, sizeof row) && strstr(row, "error_urad=-75") && strstr(row, "pwm_timeouts=4294967295"));
    puts("Recorder contracts passed.");
    return 0;
}
