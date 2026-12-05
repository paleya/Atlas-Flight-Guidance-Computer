/* Exercise each shipping radio role with memory-backed serial ports and recorder services. */
#include "bridge.h"
#include "commands.h"
#include "frame.h"
#include "link.h"
#include "recorder.h"
#include "storage.h"
#include "hil.h"
#include "dfu.h"
#include "stm32h7xx.h"
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
typedef struct {
    char input[LINE_CAPACITY], output[LINE_CAPACITY];
    size_t index, length;
    bool blocked, fail_next_write;
    bool aged, advance_tick;
    uint32_t received_at;
    size_t drop_after;
} Cable;
static Cable cable[PORT_COUNT];
static Record latest[KIND_COUNT];
static Phase phase = CALIBRATION;
static uint32_t tick;
static uint32_t sequence;
static unsigned beeps, mirrored, mirror_drops;
static bool mirror_full;
static unsigned servo_requests,pyro_requests;
static bool hil_active;
static unsigned hil_requests;
static uint32_t receive_drops[PORT_COUNT];
static uint32_t transmit_failures[PORT_COUNT];

TestRCC test_rcc;
TestSCB test_scb;
volatile uint32_t atlas_dfu_marker[2];
static jmp_buf dfu_reset;
static bool reset_expected, usb_disconnected, interrupts_masked, cache_cleaned;
static uint32_t disconnected_at;

void USB_Device_Disconnect(void) {
    CHECK(reset_expected && !usb_disconnected);
    usb_disconnected = true;
    disconnected_at = tick;
}
void osDelay(uint32_t ticks) {
    CHECK(usb_disconnected && !interrupts_masked);
    tick += ticks;
}
void __disable_irq(void) { interrupts_masked = true; }
void SCB_CleanDCache_by_Addr(volatile void *address, int32_t size) {
    CHECK(interrupts_masked && address == atlas_dfu_marker && size == sizeof atlas_dfu_marker);
    CHECK(atlas_dfu_marker[0] && atlas_dfu_marker[1] == ~atlas_dfu_marker[0]);
    cache_cleaned = true;
}
void NVIC_SystemReset(void) {
    CHECK(reset_expected && usb_disconnected && interrupts_masked && tick - disconnected_at >= 100);
    CHECK(cache_cleaned == !!(SCB->CCR & SCB_CCR_DC_Msk));
    reset_expected = usb_disconnected = interrupts_masked = cache_cleaned = false;
    SCB->CCR = 0;
    RCC->RSR = RCC_RSR_SFTRSTF | RCC_RSR_PINRSTF;
    longjmp(dfu_reset, 1);
}

bool hil_enabled(void) { return hil_active; }
const char *hil_request(HilOperation op,uint32_t id,uint32_t value,const int32_t args[6],unsigned source) {
    (void)id; (void)value; (void)args; (void)source; hil_requests++;
    if (op==HIL_STOP) { hil_active=false; return "OK"; }
    if (phase!=CALIBRATION) return "STATE";
    if (op==HIL_START) { hil_active=true; return "QUEUED"; }
    return hil_active ? "OK" : "HIL_SESSION";
}
bool estimator_initial_state(const int32_t values[6]) { return values!=NULL; }
bool flight_servo_request(unsigned channel,int32_t angle,unsigned duration) {
    CHECK(channel>=3 && channel<=6 && angle>=-30000 && angle<=30000 && duration<=2000); servo_requests++; return true;
}
const char *pyro_command(unsigned action,unsigned channel,unsigned mode,int32_t altitude) {
    (void)action; (void)channel; (void)mode; (void)altitude; pyro_requests++; return "OK";
}
static char mirror_row[LINE_CAPACITY];

static void feed(Port port, const char *payload) {
    Cable *c = &cable[port];
    CHECK(c->index == c->length);
    c->index = 0;
    c->aged = false;
    c->advance_tick = false;
    c->drop_after = 0;
    c->length = frame_encode(payload, c->input, sizeof c->input);
    CHECK(c->length);
}
/* A sender with a different encoder can put reserved bytes behind a valid CRC. */
static void feed_unchecked_radio(const char *payload, const char *ending) {
    Cable *c = &cable[PORT_RADIO];
    char wire[LINE_CAPACITY + 3];
    int n = snprintf(wire, sizeof wire, "@%s*%04X%s", payload,
                     (unsigned)frame_crc(payload, strlen(payload)), ending);
    CHECK(c->index == c->length && n > 0 && (size_t)n <= sizeof c->input);
    memcpy(c->input, wire, (size_t)n);
    c->index = 0;
    c->length = (size_t)n;
}
static void poll(uint32_t ms) {
    tick = ms;
    for (unsigned i = 0; i < PORT_COUNT; i++) cable[i].output[0] = 0;
    link_poll(ms);
}
static void normal_usb_command(unsigned id) {
    char request[48], reply[32];
    snprintf(request, sizeof request, "C1,%u,BEEP,4800,150", id);
    snprintf(reply, sizeof reply, "A1,%u,QUEUED", id);
    feed(PORT_USB, request);
    poll(tick + 2);
    if (ATLAS_GROUND) CHECK(!strcmp(cable[PORT_RADIO].output, request));
    else CHECK(!strcmp(cable[PORT_USB].output, reply) && beeps == id);
}

static void usb_dfu(void) {
    const char *local = ATLAS_GROUND ? "U1,DFU,GROUND" : "U1,DFU,FLIGHT";
    const char *peer = ATLAS_GROUND ? "U1,DFU,FLIGHT" : "U1,DFU,GROUND";
    Cable *usb = &cable[PORT_USB];
    RCC->RSR = RCC_RSR_PORRSTF | RCC_RSR_BORRSTF | RCC_RSR_PINRSTF;
    CHECK(!dfu_take_request());
    normal_usb_command(1);

    feed(PORT_RADIO, local);
    poll(tick + 2);
    CHECK(!cable[PORT_RADIO].output[0] && !usb->output[0]);
    feed(PORT_USB, peer);
    poll(tick + 2);
    CHECK(!cable[PORT_RADIO].output[0] && !usb->output[0]);
    feed(PORT_USB, local);
    usb->input[usb->length - 2] = '0'; /* Both published CRCs end in a nonzero digit. */
    poll(tick + 2);
    feed(PORT_USB, local);
    usb->aged = true;
    usb->received_at = tick;
    poll(tick + 1000);

    uint32_t magic = 0;
    for (unsigned update = 0; update < 2; ++update) {
        feed(PORT_USB, local);
        CHECK(!strcmp(usb->input, ATLAS_GROUND ? "@U1,DFU,GROUND*9886\n" : "@U1,DFU,FLIGHT*A4D9\n"));
        usb->length--; /* Split off the LF. Entry requires a complete frame. */
        poll(tick + 2);
        usb->length++;
        SCB->CCR = update ? SCB_CCR_DC_Msk : 0;
        reset_expected = true;
        if (setjmp(dfu_reset) == 0) {
            poll(tick + 2);
            CHECK(0 && "the local USB update must reset the board");
        }
        magic = atlas_dfu_marker[0];
        CHECK(dfu_take_request());
        CHECK(!atlas_dfu_marker[0] && !atlas_dfu_marker[1] && !dfu_take_request());
        RCC->RSR = RCC_RSR_PORRSTF | RCC_RSR_PINRSTF | RCC_RSR_BORRSTF;
        CHECK(!dfu_take_request());
        normal_usb_command(update + 2);
    }

    /* Even a retained valid marker cannot override a power or watchdog reset. */
    const uint32_t other_resets[] = {RCC_RSR_PORRSTF | RCC_RSR_SFTRSTF, RCC_RSR_BORRSTF,
                                     RCC_RSR_IWDG1RSTF, RCC_RSR_WWDG1RSTF, RCC_RSR_PINRSTF};
    for (unsigned i = 0; i < sizeof other_resets / sizeof *other_resets; ++i) {
        atlas_dfu_marker[0] = magic;
        atlas_dfu_marker[1] = ~magic;
        RCC->RSR = other_resets[i];
        CHECK(!dfu_take_request() && !atlas_dfu_marker[0] && !atlas_dfu_marker[1]);
        CHECK(RCC->RSR == other_resets[i]);
    }
    RCC->RSR = RCC_RSR_SFTRSTF;
    atlas_dfu_marker[1] = ~magic; /* Reset between writing the guard and committing the request. */
    CHECK(!dfu_take_request());
    atlas_dfu_marker[0] = magic; /* A missing guard must also be rejected. */
    CHECK(!dfu_take_request());
}
bool serial_pop(Port port, uint8_t *value) {
    Cable *c = &cable[port];
    if (c->index == c->length) return false;
    *value = (uint8_t)c->input[c->index++];
    if (c->drop_after && c->index == c->drop_after) receive_drops[port]++;
    return true;
}
bool serial_pop_timed(Port port, uint8_t *value, uint32_t *received_ms) {
    if (cable[port].advance_tick) tick=cable[port].received_at;
    *received_ms=cable[port].aged ? cable[port].received_at : tick;
    return serial_pop(port,value);
}
bool serial_writable(Port port) {
    return !cable[port].blocked && !cable[port].output[0];
}
bool serial_write(Port port, const uint8_t *bytes, size_t length) {
    if (!serial_writable(port)) return false;
    if (cable[port].fail_next_write) {
        cable[port].fail_next_write = false;
        return false;
    }
    if (port == PORT_CAMERA) {
        CHECK(length <= sizeof cable[port].output);
        memcpy(cable[port].output, bytes, length);
        return true;
    }
    FrameReader reader = {0};
    const char *payload = NULL;
    for (size_t i = 0; i < length; i++) payload = frame_read(&reader, bytes[i]);
    CHECK(payload && strlen(payload) < sizeof cable[port].output);
    CHECK(port != PORT_RADIO || strncmp(payload, "U1,", 3));
    strcpy(cable[port].output, payload);
    return true;
}
void serial_rearm(void) {}
uint32_t serial_drops(Port port) { return receive_drops[port]; }
uint32_t serial_tx_failures(Port port) { return transmit_failures[port]; }
uint64_t uptime_ms(void) { return tick; }
void publish(Record *r) {
    r->sequence = ++sequence;
    r->uptime_ms = tick;
    r->phase = phase;
    latest[r->kind] = *r;
}
bool read_latest(Kind kind, Record *out) {
    if (!latest[kind].sequence) return false;
    *out = latest[kind];
    return true;
}
Phase current_phase(void) { return phase; }
bool mark_pad(void) { phase = ON_PAD; return true; }
bool mark_recovered(void) {
    if (phase != LANDED) return false;
    phase = RECOVERED;
    return true;
}
void buzzer_request(unsigned hz, unsigned duration) {
    CHECK(hz == 4800 && duration == 150);
    beeps++;
}
bool set_reference(int32_t pa) { (void)pa; return true; }
void request_sensor_setup(void) {}
void set_objective_time(uint64_t utc, int source, uint32_t id) {
    (void)utc; (void)source; (void)id;
}
bool ground_log_row(const char *row) {
    if (mirror_full) {
        ++mirror_drops;
        return false;
    }
    CHECK(strlen(row) < sizeof mirror_row);
    strcpy(mirror_row, row);
    mirrored++;
    return true;
}
uint32_t ground_log_drops(void) { return mirror_drops; }
bool sd_is_open(void) { return true; }

static void recorder_link(void) {
    feed(PORT_USB, "C1,1,PAD");
    poll(1);
    CHECK(!strcmp(cable[PORT_USB].output, "A1,1,RADIO_ONLY") && phase == CALIBRATION);
    feed(PORT_RADIO, "C1,2,PING");
    poll(2);
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,2,OK"));
    feed(PORT_RADIO,"C1,101,SERVO,3,-5000,1000"); poll(3);
    CHECK(!strcmp(cable[PORT_RADIO].output,"A1,101,QUEUED") && servo_requests==1);
    feed(PORT_RADIO,"C1,101,SERVO,3,-5000,1000"); poll(4); CHECK(servo_requests==1);
    feed(PORT_RADIO,"C1,102,PYRO_CFG,2,2,300000"); poll(5); CHECK(pyro_requests==1);
    feed(PORT_RADIO, "C1,7,BEEP,4800,150");
    poll(10);
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,7,QUEUED") && beeps == 1);
    feed(PORT_RADIO, "C1,7,BEEP,4800,150");
    poll(20);
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,7,QUEUED") && beeps == 1);
    feed(PORT_RADIO, "C1,7,PAD");
    poll(30);
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,7,ID_CONFLICT") && phase == CALIBRATION);
    latest[SD_STATUS] = (Record){.sequence = 10, .kind = SD_STATUS, .value = {1}};
    poll(1000);
    CHECK(strstr(cable[PORT_RADIO].output, ",sd,online=1") && !strcmp(cable[PORT_USB].output, cable[PORT_RADIO].output));
    feed(PORT_RADIO, "C1,8,PAD");
    poll(1010);
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,8,OK") && phase == ON_PAD);
    feed(PORT_USB, "C1,9,BEEP,4800,150");
    poll(1020);
    CHECK(!strcmp(cable[PORT_USB].output, "A1,9,STATE") && beeps == 1);
    feed(PORT_RADIO,"C1,103,SERVO,3,1000,1000"); poll(1030);
    CHECK(!strcmp(cable[PORT_RADIO].output,"A1,103,STATE") && servo_requests==1);
    feed(PORT_RADIO,"C1,104,PYRO_FIRE,2"); poll(1040);
    CHECK(!strcmp(cable[PORT_RADIO].output,"A1,104,STATE") && pyro_requests==1);
    feed(PORT_RADIO,"C1,105,PYRO_DISARM"); poll(1050);
    CHECK(!strcmp(cable[PORT_RADIO].output,"A1,105,OK") && pyro_requests==2);

    phase = ASCENT;
    latest[GNSS] = (Record){.sequence = 30, .phase = phase, .kind = GNSS};
    latest[GNSS].pvt[20] = 3;
    latest[GNSS].pvt[21] = 1;
    poll(3000);
    CHECK(strstr(cable[PORT_RADIO].output, ",nav_track,fix=3") && strstr(cable[PORT_RADIO].output, "ve_mm_s="));
    /* Compact airborne height must retain qualification and use the filtered
     * height, never a shock-contaminated raw pressure altitude. */
    latest[PRESSURE] = (Record){.sequence = 31, .phase = phase, .kind = PRESSURE};
    latest[PRESSURE].value[5] = 99000;
    latest[PRESSURE].value[6] = 1;
    latest[PRESSURE].value[7] = 88000;
    latest[PRESSURE].value[8] = 0;
    poll(3010);
    CHECK(strstr(cable[PORT_RADIO].output, ",height,relative_mm=88000 relative_valid=0"));
    latest[PRESSURE].sequence++;
    latest[PRESSURE].value[8] = 1;
    poll(3510);
    CHECK(strstr(cable[PORT_RADIO].output, ",height,relative_mm=88000 relative_valid=1"));
    phase = DESCENT;
    latest[APOGEE_REPORT] = (Record){.sequence = 35, .phase = APOGEE, .kind = APOGEE_REPORT,
                                     .value = {40000, 1, 300, 9000}};
    cable[PORT_USB].blocked = true;
    poll(3610);
    CHECK(strstr(cable[PORT_RADIO].output, ",apogee,apogee_report,peak_relative_mm=40000"));
    poll(3710);
    CHECK(!cable[PORT_RADIO].output[0]);
    cable[PORT_USB].blocked = false;
    poll(3810);
    CHECK(strstr(cable[PORT_USB].output, "vn_mm_s=9000") && !cable[PORT_RADIO].output[0]);
    phase = LANDED;
    latest[PHASE_CHANGE] = (Record){.sequence = 40, .phase = phase, .kind = PHASE_CHANGE,
                                    .value = {DESCENT, LANDED}};
    poll(5000);
    CHECK(strstr(cable[PORT_RADIO].output, ",landed,phase,"));
    latest[GNSS].phase = LANDED;
    latest[GNSS].sequence++;
    poll(5100);
    CHECK(strstr(cable[PORT_RADIO].output, ",landed,location,") && !strstr(cable[PORT_RADIO].output, "ve_mm_s="));

    cable[PORT_USB].blocked = true;
    feed(PORT_USB, "C1,10,ZERO");
    poll(5200);
    feed(PORT_RADIO, "C1,11,RECOVER");
    poll(5300);
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,11,OK") && phase == RECOVERED);
    cable[PORT_USB].blocked = false;
    feed(PORT_RADIO, "C1,11,RECOVER");
    feed(PORT_USB, "C1,9,BEEP,4800,150");
    poll(9000);
    CHECK(!cable[PORT_USB].output[0] && !strcmp(cable[PORT_RADIO].output, "A1,11,OK"));
    poll(10000);
    CHECK(!cable[PORT_RADIO].output[0] && !cable[PORT_USB].output[0]);
    /* Calibration-only HIL dispatch and conflict gates, through the shipping radio parser. */
    phase=CALIBRATION;
    feed(PORT_RADIO,"C1,201,HIL_START,200000,700000,10000,1,-1,1,-1"); poll(10010);
    CHECK(hil_active && hil_requests==1 && !strcmp(cable[PORT_RADIO].output,"A1,201,QUEUED"));
    const char *blocked[]={"C1,202,PAD","C1,203,SERVO,3,1000,1000","C1,204,PYRO_ARM","C1,205,SETUP"};
    for (unsigned i=0;i<4;i++) { feed(PORT_RADIO,blocked[i]); poll(10020+i); CHECK(strstr(cable[PORT_RADIO].output,",HIL_ACTIVE")); }
    CHECK(phase==CALIBRATION && servo_requests==1 && pyro_requests==2);
    feed(PORT_RADIO,"C1,206,HIL_SET,201,150000,800000"); poll(10030);
    CHECK(hil_requests==2 && !strcmp(cable[PORT_RADIO].output,"A1,206,OK"));
    feed(PORT_USB,"C1,207,HIL_STOP"); poll(10040); CHECK(!hil_active && hil_requests==3);
    for (unsigned n=0;n<24;n++) {
        char ping[64]; snprintf(ping,sizeof ping,"C1,%u,HIL_PING,201",300+n);
        feed(PORT_RADIO,ping); poll(10041);
    }
    unsigned calls = hil_requests;
    feed(PORT_RADIO,"C1,201,HIL_START,200000,700000,10000,1,-1,1,-1"); poll(10050);
    CHECK(!hil_active && hil_requests==calls); /* Keepalives cannot evict cached START. */
    phase=RECOVERED;
    feed(PORT_USB,"C1,208,HIL_STOP"); poll(10060);
    CHECK(!strcmp(cable[PORT_USB].output,"A1,208,OK"));
    phase=CALIBRATION;
    for (unsigned p=0;p<2;p++) {
        Port port=p ? PORT_USB : PORT_RADIO;
        feed(port,"C1,500,SERVO,3,1000,1000");
        cable[port].aged=true; cable[port].received_at=11000;
        poll(12000+p);
        CHECK(!strcmp(cable[port].output,"A1,500,EXPIRED") && servo_requests==1);
        feed(port,"C1,501,PYRO_DISARM");
        cable[port].aged=true; cable[port].received_at=11000;
        unsigned before=pyro_requests; poll(12010+p);
        CHECK(!strcmp(cable[port].output,"A1,501,OK") && pyro_requests==before+1);
    }
    /* An IRQ can capture the next millisecond after link_poll's time snapshot. */
    feed(PORT_USB,"C1,502,BEEP,4800,150");
    cable[PORT_USB].aged=cable[PORT_USB].advance_tick=true;
    cable[PORT_USB].received_at=13001; unsigned before=beeps;
    poll(13000);
    CHECK(!strcmp(cable[PORT_USB].output,"A1,502,QUEUED") && beeps==before+1);
}

static void expect_sensor_reply(unsigned id, unsigned device, const char *result) {
    char request[64], answer[72];
    snprintf(request, sizeof request, "C1,%u,SENSOR_CHECK,%u", id, device);
    snprintf(answer, sizeof answer, "A1,%u,%s", id, result);
    feed(PORT_RADIO, request);
    poll(tick + 1);
    CHECK(!strcmp(cable[PORT_RADIO].output, answer));
}

static void sensor_queries(void) {
    const char *invalid[] = {"C1,1,SENSOR_CHECK", "C1,1,SENSOR_CHECK,0", "C1,1,SENSOR_CHECK,8",
                             "C1,1,SENSOR_CHECK,-1", "C1,1,SENSOR_CHECK,1,2", "C1,1,SENSOR_CHECK,1a"};
    Command command;
    for (size_t i = 0; i < sizeof invalid / sizeof invalid[0]; i++) CHECK(!command_parse(invalid[i], &command));

    if (ATLAS_GROUND) {
        feed(PORT_USB, "C1,44,SENSOR_CHECK,7");
        poll(1);
        CHECK(!strcmp(cable[PORT_RADIO].output, "C1,44,SENSOR_CHECK,7") && !cable[PORT_USB].output[0]);
        feed(PORT_RADIO, "A1,44,SENSOR_SAMPLE");
        poll(2);
        CHECK(!strcmp(cable[PORT_USB].output, "A1,44,SENSOR_SAMPLE") && mirrored == 0);
        return;
    }

    feed(PORT_RADIO, "C1,99,BEEP,4800,150");
    poll(1);
    CHECK(beeps == 1);
    Record samples[] = {
        {.kind = IMU, .value = {[4] = 2049}},
        {.kind = HIGH_G, .value = {20}},
        {.kind = MAGNETIC, .value = {130000, 130000, 130000}},
        {.kind = PRESSURE, .value = {[2] = 101325, [6] = 1}},
        {.kind = BNO_ROTATION, .value = {16384, 0, 0, 0, 3}},
        {.kind = GNSS, .pvt = {[20] = 3, [21] = 1}},
        {.kind = ADC_RAW}
    };
    for (unsigned i = 0; i < sizeof samples / sizeof samples[0]; i++) {
        unsigned device = i + 1;
        expect_sensor_reply(100 + i, device, "SENSOR_NO_SAMPLE");
        publish(&samples[i]);
        const char *expected = device == DEV_ADC ? "SENSOR_SAMPLE" : "SENSOR_OK";
        expect_sensor_reply(110 + i, device, expected);
        latest[samples[i].kind].sequence = 0;
        expect_sensor_reply(110 + i, device, expected); /* Repeat returns the original observation. */
    }
    expect_sensor_reply(110, DEV_MS, "ID_CONFLICT");
    expect_sensor_reply(99, DEV_MS, "ID_CONFLICT");
    feed(PORT_RADIO, "C1,99,BEEP,4800,150");
    poll(tick + 1);
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,99,QUEUED") && beeps == 1);
    Record bad = {.kind = PRESSURE};
    publish(&bad);
    expect_sensor_reply(130, DEV_MS, "SENSOR_CHECK_READING");
    tick += 2001;
    expect_sensor_reply(131, DEV_MS, "SENSOR_STALE");
    latest[PRESSURE].uptime_ms = tick + 100;
    expect_sensor_reply(132, DEV_MS, "SENSOR_STALE");
    hil_active = true;
    expect_sensor_reply(133, DEV_MS, "HIL_ACTIVE");
    hil_active = false;
    phase = ON_PAD;
    expect_sensor_reply(134, DEV_MS, "STATE");
    phase = RECOVERED;
    feed(PORT_RADIO, "C1,135,SENSOR_CHECK,4");
    poll(tick + 1);
    CHECK(!cable[PORT_RADIO].output[0]);
}
static void camera_info(const uint8_t *response, size_t length) {
    Cable *cam = &cable[PORT_CAMERA];
    CHECK(cam->index == cam->length && length < sizeof cam->input);
    memcpy(cam->input, response, length);
    cam->index = 0;
    cam->length = length;
}
static void camera_link(bool toggle) {
    const uint8_t probe[] = {0xcc, 0, 0x60};
    const uint8_t start[] = {0xcc, 1, 3, 0x98}, stop[] = {0xcc, 1, 4, 0xcc};
    const uint8_t shutter[] = {0xcc, 1, 1, 0xe7};
    const uint8_t info[] = {0xcc, 1, toggle ? 1 : 0xc0, 0, toggle ? 0x82 : 0x9d};
    Cable *cam = &cable[PORT_CAMERA];
    poll(10);
    CHECK(!memcmp(cam->output, probe, sizeof probe));
    const uint8_t bad[] = {0xcc, 1, 0xc0, 0, 0};
    camera_info(bad, sizeof bad);
    feed(PORT_RADIO, "C1,33,CAM,START");
    poll(12);
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,33,NO_CAMERA"));
    camera_info(info, sizeof info);
    poll(20);
    CHECK(latest[CAMERA_STATUS].value[0] == 1 && !cam->output[0]);
    if (toggle) {
        feed(PORT_RADIO, "C1,34,CAM,START");
        poll(30);
        CHECK(!strcmp(cable[PORT_RADIO].output, "A1,34,CAM_MODE_UNKNOWN"));
        feed(PORT_RADIO, "C1,35,CAM,CONFIRM_STANDBY");
        poll(40);
        CHECK(!strcmp(cable[PORT_RADIO].output, "A1,35,OK") && !cam->output[0]);
    }
    cam->blocked = true;
    feed(PORT_RADIO, "C1,36,PAD");
    poll(50);
    poll(52);
    CHECK(!cam->output[0] && latest[CAMERA_STATUS].value[3] == 2);
    cam->blocked = false;
    poll(54);
    CHECK(!memcmp(cam->output, toggle ? shutter : start, sizeof start));
    phase = ASCENT;
    poll(60);
    CHECK(!cam->output[0]);
    phase = DESCENT;
    poll(70);
    CHECK(!cam->output[0]);
    phase = LANDED;
    feed(PORT_RADIO, "C1,37,RECOVER");
    poll(80);
    CHECK(!memcmp(cam->output, toggle ? shutter : stop, sizeof stop));
    CHECK(!strcmp(cable[PORT_RADIO].output, "A1,37,OK"));
    poll(84);
    CHECK(!cam->output[0] && !cable[PORT_RADIO].output[0]);
    /* A valid reply can arrive on the first poll after the old session expires. */
    poll(3010);
    CHECK(!memcmp(cam->output, probe, sizeof probe) && latest[CAMERA_STATUS].value[0]);
    camera_info(info, sizeof info);
    poll(3030);
    CHECK(latest[CAMERA_STATUS].value[0]);
    if (toggle) CHECK(!cam->output[0] && latest[CAMERA_STATUS].value[3] == 4);
    else CHECK(!memcmp(cam->output, stop, sizeof stop));
    poll(7000);
    CHECK(!memcmp(cam->output, probe, sizeof probe) && !latest[CAMERA_STATUS].value[0]);
    camera_info(info, sizeof info);
    poll(7002);
    if (toggle) CHECK(!cam->output[0] && latest[CAMERA_STATUS].value[3] == 4);
    else CHECK(!memcmp(cam->output, stop, sizeof stop));
}
static void camera_tx_timeout(bool toggle) {
    const uint8_t start[] = {0xcc, 1, 3, 0x98};
    const uint8_t shutter[] = {0xcc, 1, 1, 0xe7};
    const uint8_t info[] = {0xcc, 1, toggle ? 1 : 0xc0, 0, toggle ? 0x82 : 0x9d};
    Cable *cam = &cable[PORT_CAMERA];
    poll(10);
    camera_info(info, sizeof info);
    poll(20);
    if (toggle) {
        feed(PORT_RADIO, "C1,35,CAM,CONFIRM_STANDBY");
        poll(40);
    }
    phase = ON_PAD;
    poll(50);
    CHECK(!memcmp(cam->output, toggle ? shutter : start, sizeof start));
    CHECK(latest[CAMERA_STATUS].value[3] == 2); /* Pending UART completion. */
    cam->blocked = true;
    poll(549);
    CHECK(latest[CAMERA_STATUS].value[3] == 2);

    cam->blocked = false;
    transmit_failures[PORT_CAMERA]++;
    poll(550);
    if (toggle) {
        CHECK(!cam->output[0] && latest[CAMERA_STATUS].value[3] == 4);
        CHECK(latest[CAMERA_STATUS].value[4] == 0);
        poll(552);
        CHECK(!cam->output[0]);
    } else {
        CHECK(!memcmp(cam->output, start, sizeof start));
        poll(552);
        CHECK(!cam->output[0] && latest[CAMERA_STATUS].value[3] == 3);
        CHECK(latest[CAMERA_STATUS].value[4] == 2);
    }
}
static void ground_link(void) {
    /* Relay the recorder's mounting record to both USB and the ground SD mirror. */
    const Record boot = {.kind = BOOT, .phase = CALIBRATION, .sequence = 1, .uptime_ms = 5,
                         .value = {1, 0, 0, 3, 4, 5, 6, 1}};
    char data[LINE_CAPACITY] = "D1,";
    CHECK(record_csv(&boot, data + 3, sizeof data - 3));
    CHECK(strstr(data, "fin0_pwm=3 fin90_pwm=4 fin180_pwm=5 fin270_pwm=6 crown_cw_horn_dir=1"));
    feed(PORT_RADIO, data);
    poll(100);
    CHECK(!strcmp(cable[PORT_USB].output, data) && !strcmp(mirror_row, data + 3));
    CHECK(mirrored == 1 && bridge_rx_frames() == 1);
    feed(PORT_RADIO, data);
    cable[PORT_RADIO].input[4] ^= 1;
    poll(110);
    CHECK(!cable[PORT_USB].output[0] && mirrored == 1);
    feed(PORT_USB, "C1,7,ZERO");
    poll(120);
    CHECK(!strcmp(cable[PORT_RADIO].output, "C1,7,ZERO"));
    feed(PORT_RADIO, "A1,7,OK");
    poll(130);
    CHECK(!strcmp(cable[PORT_USB].output, "A1,7,OK") && mirrored == 1);
    poll(1200);
    CHECK(!strcmp(cable[PORT_USB].output, "G1,1,1,0,0,1,-1"));
    feed(PORT_USB,"C1,301,HIL_START,200000,700000,10000,1,-1,1,-1"); poll(1210);
    CHECK(!strcmp(cable[PORT_RADIO].output,"C1,301,HIL_START,200000,700000,10000,1,-1,1,-1"));
    CHECK(!hil_requests); /* The ground MCU forwards; it never starts its own test. */

    /* A busy USB endpoint at the status deadline must not consume the report. */
    feed(PORT_RADIO, data);
    poll(2200);
    CHECK(!strcmp(cable[PORT_USB].output, data) && mirrored == 2);
    cable[PORT_USB].blocked = true;
    poll(2201);
    CHECK(!cable[PORT_USB].output[0]);
    cable[PORT_USB].blocked = false;
    cable[PORT_USB].fail_next_write = true;
    poll(2202);
    CHECK(!cable[PORT_USB].output[0]);
    poll(2203);
    CHECK(!strcmp(cable[PORT_USB].output, "G1,2,1,0,0,1,-1"));
    poll(2204);
    CHECK(!cable[PORT_USB].output[0]);

    const char *invalid[] = {"D1,broken\rrow", "D1,extra*delimiter", "D1,broken\trow"};
    for (unsigned i = 0; i < sizeof invalid / sizeof *invalid; ++i) {
        feed_unchecked_radio(invalid[i], "\n");
        poll(2300 + i);
        CHECK(!cable[PORT_USB].output[0] && mirrored == 2);
        char wire[LINE_CAPACITY];
        CHECK(!frame_encode(invalid[i], wire, sizeof wire));
    }
    char limit[LINE_CAPACITY];
    memset(limit, 'a', sizeof limit);
    memcpy(limit, "D1,", 3);
    limit[LINE_CAPACITY - 7] = 0; /* One byte beyond the protocol limit. */
    feed_unchecked_radio(limit, "\n");
    poll(2310);
    poll(2311);
    CHECK(!cable[PORT_USB].output[0] && mirrored == 2);
    limit[LINE_CAPACITY - 8] = 0;
    feed_unchecked_radio(limit, "\r\n");
    poll(2312);
    poll(2313);
    CHECK(!strcmp(cable[PORT_USB].output, limit) && !strcmp(mirror_row, limit + 3));
    CHECK(mirrored == 3 && bridge_rx_frames() == 3);
    poll(3300);
    CHECK(!strcmp(cable[PORT_USB].output, "G1,3,5,0,0,1,-1"));

    /* USB backpressure and a full mirror queue are independently reported. */
    cable[PORT_USB].blocked = true;
    for (unsigned i = 0; i < 7; ++i) {
        feed(PORT_RADIO, data);
        poll(3310 + i);
    }
    CHECK(mirrored == 10);
    cable[PORT_USB].blocked = false;
    for (unsigned i = 0; i < 6; ++i) {
        poll(3320 + i);
        CHECK(!strcmp(cable[PORT_USB].output, data));
    }
    poll(3326);
    CHECK(!cable[PORT_USB].output[0]);
    mirror_full = true;
    feed(PORT_RADIO, data);
    poll(3330);
    CHECK(!strcmp(cable[PORT_USB].output, data) && mirrored == 10);
    poll(4300);
    CHECK(!strcmp(cable[PORT_USB].output, "G1,11,5,1,1,1,-1"));

    /* No delayed arming/test backlog may run after a radio outage or Stop. */
    cable[PORT_RADIO].blocked = true;
    feed(PORT_USB,"C1,401,PYRO_ARM"); poll(4400);
    feed(PORT_USB,"C1,402,PYRO_FIRE,1"); poll(4401);
    feed(PORT_USB,"C1,403,PYRO_DISARM"); poll(4402);
    cable[PORT_RADIO].blocked = false; poll(4403);
    CHECK(!strcmp(cable[PORT_RADIO].output,"C1,403,PYRO_DISARM"));
    poll(4404); CHECK(!cable[PORT_RADIO].output[0]);
    cable[PORT_RADIO].blocked = true;
    feed(PORT_USB,"C1,404,HIL_START,200000,700000,10000,1,-1,1,-1"); poll(4500);
    feed(PORT_USB,"C1,405,HIL_STOP"); poll(4501);
    cable[PORT_RADIO].blocked = false; poll(4502);
    CHECK(!strcmp(cable[PORT_RADIO].output,"C1,405,HIL_STOP"));
    cable[PORT_RADIO].blocked = true;
    feed(PORT_USB,"C1,406,SERVO,3,1000,1000"); poll(4600);
    cable[PORT_RADIO].blocked = false; poll(5600);
    CHECK(!cable[PORT_RADIO].output[0]);
    /* Expiry uses subtraction across the 32-bit transport clock wrap. */
    cable[PORT_RADIO].blocked = true;
    feed(PORT_USB,"C1,407,PYRO_ARM"); poll(UINT32_MAX-500);
    cable[PORT_RADIO].blocked = false; poll(499);
    CHECK(!cable[PORT_RADIO].output[0]);

    /* A damaged binary modem prefix must not consume a good ASCII frame. */
    feed(PORT_USB,"C1,408,PING");
    poll(510); CHECK(!strcmp(cable[PORT_RADIO].output,"C1,408,PING"));
    feed(PORT_RADIO,"A1,408,OK");
    Cable *radio=&cable[PORT_RADIO];
    memmove(radio->input+2,radio->input,radio->length);
    radio->input[0]=(char)0xfe; radio->input[1]=(char)0xff; radio->length+=2;
    poll(511); CHECK(!strcmp(cable[PORT_USB].output,"A1,408,OK"));

    /* Never join a command across a long receive gap or reported byte loss. */
    for (unsigned fault=0;fault<2;fault++) {
        feed(PORT_USB,"C1,409,PYRO_ARM");
        Cable *usb=&cable[PORT_USB]; size_t total=usb->length;
        usb->length=8; poll(600+fault*1000);
        usb->length=total;
        if (fault) receive_drops[PORT_USB]++;
        poll(fault ? 1601 : 851);
        CHECK(!cable[PORT_RADIO].output[0]);
    }
    feed(PORT_USB,"C1,410,PING"); poll(1602);
    CHECK(!strcmp(cable[PORT_RADIO].output,"C1,410,PING"));
    feed(PORT_USB,"C1,411,PYRO_ARM");
    cable[PORT_USB].aged=true; cable[PORT_USB].received_at=1603;
    poll(3603);
    CHECK(!cable[PORT_RADIO].output[0] && !strcmp(cable[PORT_USB].output,"A1,411,EXPIRED"));
    for (unsigned at_end=0;at_end<2;at_end++) {
        feed(PORT_USB,"C1,412,PYRO_ARM");
        cable[PORT_USB].drop_after=at_end ? cable[PORT_USB].length : 8;
        poll(3610+at_end);
        CHECK(!cable[PORT_RADIO].output[0]);
    }
    feed(PORT_USB,"C1,413,PING"); poll(3620);
    CHECK(!strcmp(cable[PORT_RADIO].output,"C1,413,PING"));
}
static void receive_boundaries(void) {
    const char *row = "D1,16,100,,calibration,health,log_drops=0";
    const struct {
        uint32_t first_byte, last_byte, first_poll, last_poll;
        bool accepted;
    } timing[] = {
        {100, 375, 400, 401, false},
        {600, 601, 700, 1001, true},
        {UINT32_MAX - 20, 10, 20, 21, true},
    };
    Cable *radio = &cable[PORT_RADIO];
    unsigned expected_rows = 0;
    for (unsigned i = 0; i < sizeof timing / sizeof timing[0]; i++) {
        feed(PORT_RADIO, row);
        size_t length = radio->length;
        radio->length = 10;
        radio->aged = true;
        radio->received_at = timing[i].first_byte;
        poll(timing[i].first_poll);
        CHECK(mirrored == expected_rows);
        radio->length = length;
        radio->received_at = timing[i].last_byte;
        poll(timing[i].last_poll);
        expected_rows += timing[i].accepted;
        CHECK(mirrored == expected_rows);
    }

    /* A truncated modem prefix can end before its length or before its payload. */
    for (unsigned prefix = 1; prefix <= 2; prefix++) {
        feed(PORT_RADIO, row);
        memmove(radio->input + prefix, radio->input, radio->length);
        radio->input[0] = (char)0xfe;
        radio->length += prefix;
        if (prefix == 2) {
            radio->input[1] = 9;
            size_t length = radio->length;
            radio->length = prefix;
            radio->aged = true;
            radio->received_at = 100;
            poll(400);
            CHECK(mirrored == expected_rows);
            radio->length = length;
            radio->received_at = 300;
        }
        poll(prefix == 1 ? 25 : 401);
        expected_rows++;
        CHECK(mirrored == expected_rows && !strcmp(mirror_row, row + 3));
    }
}
static void outage_telemetry(void) {
    const Phase phases[] = {ON_PAD, BOOST, COAST, DESCENT};
    tick = 1000;
    for (unsigned i = 0; i < sizeof phases / sizeof *phases; i++) {
        phase = phases[i];
        Record devices = {.kind = DEVICES, .value = {1, 0, 0, 0, 0, 1, 0}};
        Record status = {.kind = ESTIMATOR_STATUS, .value = {100, 3, 1, 0}};
        Record pressure = {.kind = PRESSURE, .value = {0, 0, 100000, 1800, 100000, 50, 1}};
        publish(&devices);
        publish(&status);
        publish(&pressure);
        /* A USB outage must not suppress delivery to the other endpoint. */
        cable[PORT_USB].blocked = true;
        for (unsigned pass = 0; pass < 2; pass++) {
            Port port = pass ? PORT_USB : PORT_RADIO;
            if (pass) cable[PORT_USB].blocked = false;
            bool have_devices = false, have_status = false, have_pressure = false;
            for (unsigned n = 0; n < 8; n++) {
                poll(tick + 2);
                const char *row = cable[port].output;
                if (strstr(row, ",devices,") && strstr(row, "lsm6=1") && strstr(row, "gnss=1")) have_devices = true;
                if (strstr(row, ",estimator_status,") && strstr(row, "aligned=1 valid=0")) have_status = true;
                if (strstr(row, ",ms5611,") || strstr(row, ",height,")) have_pressure = true;
            }
            CHECK(have_devices && have_status && have_pressure);
        }
        tick += 1000;
    }
    phase = RECOVERED;
    Record devices = {.kind = DEVICES}, status = {.kind = ESTIMATOR_STATUS};
    publish(&devices);
    publish(&status);
    poll(tick + 1001);
    CHECK(!cable[PORT_RADIO].output[0] && !cable[PORT_USB].output[0]);
}
int main(int argc, char **argv) {
    if (argc == 2 && !strcmp(argv[1], "sensor-queries")) { sensor_queries(); return 0; }
    if (argc == 2 && !strcmp(argv[1], "usb-dfu")) { usb_dfu(); return 0; }
    if (argc == 2 && !strcmp(argv[1], "outage")) { outage_telemetry(); return 0; }
    if (argc == 2 && !strcmp(argv[1], "receive-boundaries")) { receive_boundaries(); return 0; }
    if (argc == 2 && (!strcmp(argv[1], "direct-tx-timeout") || !strcmp(argv[1], "toggle-tx-timeout"))) {
        camera_tx_timeout(!strcmp(argv[1], "toggle-tx-timeout"));
        return 0;
    }
    if (argc == 2) camera_link(!strcmp(argv[1], "toggle"));
    else if (ATLAS_GROUND) ground_link();
    else recorder_link();
    return 0;
}
