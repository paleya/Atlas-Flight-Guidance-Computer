/* Exercise each shipping radio role with memory-backed serial ports and recorder services. */
#include "bridge.h"
#include "frame.h"
#include "link.h"
#include "recorder.h"
#include "storage.h"
#include "hil.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
typedef struct {
    char input[LINE_CAPACITY], output[LINE_CAPACITY];
    size_t index, length;
    bool blocked;
} Cable;
static Cable cable[PORT_COUNT];
static Record latest[KIND_COUNT];
static Phase phase = CALIBRATION;
static uint32_t tick;
static uint32_t sequence;
static unsigned beeps, mirrored;
static unsigned servo_requests,pyro_requests;
static bool hil_active;
static unsigned hil_requests;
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
    c->length = frame_encode(payload, c->input, sizeof c->input);
    CHECK(c->length);
}
static void poll(uint32_t ms) {
    tick = ms;
    for (unsigned i = 0; i < PORT_COUNT; i++) cable[i].output[0] = 0;
    link_poll(ms);
}
bool serial_pop(Port port, uint8_t *value) {
    Cable *c = &cable[port];
    if (c->index == c->length) return false;
    *value = (uint8_t)c->input[c->index++];
    return true;
}
bool serial_writable(Port port) {
    return !cable[port].blocked && !cable[port].output[0];
}
bool serial_write(Port port, const uint8_t *bytes, size_t length) {
    if (!serial_writable(port)) return false;
    if (port == PORT_CAMERA) {
        CHECK(length <= sizeof cable[port].output);
        memcpy(cable[port].output, bytes, length);
        return true;
    }
    FrameReader reader = {0};
    const char *payload = NULL;
    for (size_t i = 0; i < length; i++) payload = frame_read(&reader, bytes[i]);
    CHECK(payload && strlen(payload) < sizeof cable[port].output);
    strcpy(cable[port].output, payload);
    return true;
}
void serial_rearm(void) {}
uint32_t serial_drops(Port port) { (void)port; return 0; }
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
    CHECK(strlen(row) < sizeof mirror_row);
    strcpy(mirror_row, row);
    mirrored++;
    return true;
}
uint32_t ground_log_drops(void) { return 0; }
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
    phase = DESCENT;
    latest[APOGEE_REPORT] = (Record){.sequence = 35, .phase = APOGEE, .kind = APOGEE_REPORT,
                                     .value = {40000, 1, 300, 9000}};
    cable[PORT_USB].blocked = true;
    poll(3100);
    CHECK(strstr(cable[PORT_RADIO].output, ",apogee,apogee_report,peak_relative_mm=40000"));
    poll(3200);
    CHECK(!cable[PORT_RADIO].output[0]);
    cable[PORT_USB].blocked = false;
    poll(3300);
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
    feed(PORT_RADIO,"C1,201,HIL_START,200000,700000,10000,1,-1,1,-1"); poll(10050);
    CHECK(!hil_active && hil_requests==3); /* Cached START ack must not restart after Stop. */
    phase=RECOVERED;
    feed(PORT_USB,"C1,208,HIL_STOP"); poll(10060);
    CHECK(!strcmp(cable[PORT_USB].output,"A1,208,OK"));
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
    poll(5000);
    CHECK(!memcmp(cam->output, probe, sizeof probe) && !latest[CAMERA_STATUS].value[0]);
    camera_info(info, sizeof info);
    poll(5002);
    if (toggle) CHECK(!cam->output[0] && latest[CAMERA_STATUS].value[3] == 4);
    else CHECK(!memcmp(cam->output, stop, sizeof stop));
}
static void ground_link(void) {
    const char *data = "D1,17,500,1795200000500,calibration,devices,lsm6=0";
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
}
int main(int argc, char **argv) {
    if (argc == 2) camera_link(!strcmp(argv[1], "toggle"));
    else if (ATLAS_GROUND) ground_link();
    else recorder_link();
    return 0;
}
