#include "link.h"
#include "recorder.h"
#include "serial.h"
#include "frame.h"
#include "commands.h"
#include "dfu.h"
#include "radio_status.h"
#include "bridge.h"
#include "storage.h"
#include "camera.h"
#include "onboard.h"
#include "roll_flight.h"
#include "pyro_service.h"
#include "hil.h"
#include "sensor_query.h"
#include "flight_sim.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    char lines[6][LINE_CAPACITY];
    uint32_t queued_at[6];
    unsigned n, first;
} Outbox;
typedef struct {
    uint32_t id;
    char request[112], answer[72];
} Reply;
static Outbox outbox[2];
static FrameReader input[2];
static ModemStatusReader modem;
/* Frequent HIL keepalives must not evict the replies that prevent a delayed
 * START, servo request or deployment command from running twice. */
static Reply remembered[2][2][8];
/* Keep the most recent diagnostic reply per device and source port. Polling
 * sensors cannot evict an operator request or keepalive from its replay cache. */
static struct {
    uint32_t id;
    const char *result;
} sensor_replies[2][DEV_ADC];
static unsigned next_reply[2][2], cursor[2];
static uint32_t last_sent[2][KIND_COUNT], last_at[2][KIND_COUNT], lost_tx[2];
static char encoded[LINE_CAPACITY], data[LINE_CAPACITY];
/* Telemetry bytes per second offered to the radio in Calibration (see send_sample): under half
 * of what the 57600 baud port can carry, so the modem's buffer stays empty and its
 * return slots stay free for commands. */
enum { PACE_BYTES_PER_S=2400 };
static uint32_t pace_at, pace_credit;
static unsigned index_for(Port p) {
    return p == PORT_USB ? 1 : 0;
}
bool queue_frame(Port p, const char *payload) {
    unsigned i = index_for(p);
    Outbox *q = &outbox[i];
    if (q->n == 6) {
        lost_tx[i]++;
        return false;
    }
    char *dst = q->lines[(q->first + q->n) % 6];
    if (!frame_encode(payload, dst, LINE_CAPACITY)) {
        return false;
    }
    q->queued_at[(q->first + q->n) % 6] = (uint32_t)uptime_ms();
    q->n++;
    return true;
}
void discard_queued_frames(Port p) {
    Outbox *q = &outbox[index_for(p)];
    lost_tx[index_for(p)] += q->n;
    q->n = 0;
}
static void drain(Port p) {
    Outbox *q = &outbox[index_for(p)];
    /* A recovered radio must not execute a backlog of old operator actions.
     * The ground-to-radio queue contains commands only. Telemetry and replies
     * on the other queues retain their normal bounded retry behavior. */
    while (ATLAS_GROUND && p == PORT_RADIO && q->n &&
           (uint32_t)((uint32_t)uptime_ms() - q->queued_at[q->first]) >= 1000) {
        q->first = (q->first + 1) % 6;
        q->n--;
        lost_tx[index_for(p)]++;
    }
    if (!q->n) {
        return;
    }
    char *s = q->lines[q->first];
    if (serial_write(p, (uint8_t *)s, strlen(s))) {
        q->first = (q->first + 1) % 6;
        q->n--;
    }
}
static const char *apply(const Command *c, Port p) {
    Phase phase = current_phase();
    if ((c->action == CMD_PAD || c->action == CMD_RECOVER || c->action == CMD_PING) && p != PORT_RADIO) {
        return "RADIO_ONLY";
    }
    if (c->action == CMD_RECOVER) {
        return mark_recovered() ? "OK" : "STATE";
    }
    if (c->action==CMD_PYRO_DISARM) return pyro_command(PYRO_CMD_DISARM,0,0,0);
    if (c->action>=CMD_HIL_START && c->action<=CMD_HIL_SCENARIO)
        return hil_request((HilOperation)(c->action-CMD_HIL_START),c->id,(uint32_t)c->value,c->args,index_for(p));
    if (hil_enabled() && c->action!=CMD_TIME && c->action!=CMD_PING &&
        c->action!=CMD_BEEP && c->action!=CMD_CAMERA) return "HIL_ACTIVE";
    if (c->action==CMD_SERVO && (phase==CALIBRATION || phase==LANDED))
        return flight_servo_request((unsigned)c->value,c->args[0],c->duration) ? "QUEUED" : "STATE";
    if (phase != CALIBRATION && !(c->action == CMD_TIME && phase == ON_PAD)) {
        return "STATE";
    }
    switch (c->action) {
    case CMD_PING:
        return "OK";
    case CMD_FLIGHT_SIM:
        return flight_sim_request();
    case CMD_TIME:
        set_objective_time(c->value, p == PORT_USB ? 1 : 2, c->id);
        return "OK";
    case CMD_PAD:
        return mark_pad() ? "OK" : "NOT_READY";
    case CMD_REFERENCE:
    case CMD_ZERO:
        if (!set_reference((int32_t)c->value)) return "NO_PRESSURE";
        if (c->action==CMD_ZERO) { const int32_t zero[6]={0}; estimator_initial_state(zero); request_sensor_setup(); }
        return "OK";
    case CMD_INITIAL:
        return estimator_initial_state(c->args) ? "OK" : "RANGE";
    case CMD_PYRO_CONFIG:
        return pyro_command(PYRO_CMD_CONFIG,(unsigned)c->value-1,(unsigned)c->args[0],c->args[1]);
    case CMD_PYRO_ARM: return pyro_command(PYRO_CMD_ARM,0,0,0);
    case CMD_PYRO_FIRE: return pyro_command(PYRO_CMD_FIRE,(unsigned)c->value-1,0,0);
    case CMD_SETUP:
        request_sensor_setup();
        return "QUEUED";
    case CMD_SENSOR_CHECK: {
        Record sample;
        bool found = read_latest(sensor_query_kind((Device)c->value), &sample);
        return sensor_query_result(found ? &sample : NULL, uptime_ms());
    }
    case CMD_BEEP:
        buzzer_request((unsigned)c->value, c->duration);
        return "QUEUED";
    case CMD_CAMERA:
        return camera_request((CameraRequest)c->value);
    default:
        return "STATE";
    }
}
static void queue_result(Port p, uint32_t id, const char *result) {
    char answer[72];
    snprintf(answer, sizeof answer, "A1,%" PRIu32 ",%s", id, result);
    queue_frame(p, answer);
}
static void vehicle_command(Port p, const char *payload) {
    static uint32_t recovery_id;
    Command c;
    if (!command_parse(payload, &c) || strlen(payload) >= sizeof remembered[0][0][0].request) {
        return;
    }
    unsigned i = index_for(p);
    unsigned group = c.action == CMD_HIL_KEEPALIVE;
    if (current_phase() == RECOVERED &&
        c.action!=CMD_PYRO_DISARM && c.action!=CMD_HIL_STOP &&
        !(p == PORT_RADIO && c.action == CMD_RECOVER && c.id == recovery_id)) return;
    for (unsigned bank = 0; bank < 2; bank++) for (unsigned j = 0; j < 8; j++) {
        Reply *r = &remembered[i][bank][j];
        if (r->id != c.id) {
            continue;
        }
        if (!strcmp(payload, r->request)) {
            queue_frame(p, r->answer);
        } else {
            queue_result(p, c.id, "ID_CONFLICT");
        }
        return;
    }
    for (unsigned device = DEV_LSM; device <= DEV_ADC; device++) {
        if (sensor_replies[i][device-1].id != c.id) continue;
        bool same = c.action == CMD_SENSOR_CHECK && c.value == device;
        queue_result(p, c.id, same ? sensor_replies[i][device-1].result : "ID_CONFLICT");
        return;
    }
    if (c.action == CMD_SENSOR_CHECK) {
        unsigned slot = (unsigned)c.value - 1;
        const char *result = apply(&c, p);
        sensor_replies[i][slot].id = c.id;
        sensor_replies[i][slot].result = result;
        queue_result(p, c.id, result);
        return;
    }
    Reply *r = &remembered[i][group][next_reply[i][group]++ % 8];
    r->id = c.id;
    strcpy(r->request, payload);
    const char *result = apply(&c, p);
    snprintf(r->answer, sizeof r->answer, "A1,%" PRIu32 ",%s", c.id, result);
    if (c.action == CMD_RECOVER && current_phase() == RECOVERED) {
        /* Prioritize recovery and purge queued traffic on both recorder ports. */
        outbox[0].n = outbox[1].n = 0;
        recovery_id = c.id;
    }
    queue_frame(p, r->answer);
}
static bool airborne(Phase phase) {
    return phase == ASCENT || phase == BOOST || phase == COAST || phase == APOGEE || phase == DESCENT;
}
static void discard_partial(Port p, unsigned i) {
    if (input[i].collecting) input[i].errors++;
    input[i].collecting = false;
    input[i].used = 0;
    if (p == PORT_RADIO) modem.used = 0;
}
static unsigned interval(Phase phase, Kind k) {
    if ((k==HIL_STATUS || k==HIL_TELEMETRY) && phase==CALIBRATION) return k==HIL_STATUS || hil_enabled() ? 200 : 0;
    if (phase == RECOVERED) {
        return 0;
    }
    /* Test images, simulated flight only: the control records, to check the law in coast. */
    if ((k==ROLL_CONTROL || k==SERVO_OUTPUT) && phase!=CALIBRATION && flight_sim_active()) return 200;
    if (k == GNSS) {
        return phase == LANDED ? 2000 : 200;
    }
    if (k == PHASE_CHANGE || k == APOGEE_REPORT || k == FLIGHT_STATUS) {
        return 1;
    }
    if (phase == LANDED) {
        if (k == SD_STATUS) return 1;
        return k == LAST_LOCATION ? 2000 : 0;
    }
    if (k == DEVICES && (phase == ON_PAD || airborne(phase))) return 1000;
    if (airborne(phase)) {
        if (k == ESTIMATOR_STATUS) return 1000;
        if (k==PYRO_STATUS || (k>=PYRO_CHANNEL_1 && k<=PYRO_CHANNEL_5)) return 500;
        return k == ESTIMATED_MOTION ? 200 : k == PRESSURE ? 500 : 0;
    }
    if (phase == ON_PAD) {
        if (k==PYRO_STATUS || (k>=PYRO_CHANNEL_1 && k<=PYRO_CHANNEL_5)) return 500;
        if (k==ESTIMATED_MOTION || k==ESTIMATED_POLAR || k==ESTIMATED_ANGULAR || k==ESTIMATOR_STATUS) return 250;
        return k == PRESSURE || k == IMU || k == RAILS || k == CONTINUITY || k == HEALTH ||
                       k == SD_STATUS || k == CAMERA_STATUS ? 400 : 0;
    }
    return k == PRESSURE_PROM || k == BOOT || k == CLOCK_SYNC ? 1 : 160;
}
static void send_sample(Port p, uint32_t now) {
    unsigned ch = index_for(p);
    if (outbox[ch].n || !serial_writable(p)) {
        return;
    }
    Phase phase = current_phase();
    /* Sent ahead of the rotation: the HIL session's records, then (in Calibration) the status an
     * operator needs before commanding anything. The rotation then gives every other record
     * type its turn: a record sent from this list does not move the rotation's place. */
    const Kind priority[]={HIL_STATUS,HIL_TELEMETRY,ROLL_CONTROL,SERVO_OUTPUT,PYRO_STATUS,FLIGHT_STATUS,HEALTH};
    enum { SESSION_FIRST=1, STATUS_FIRST=4, FIRST=7 };
    bool hil=hil_enabled();
    /* In Calibration the radio is paced. Unpaced, the raw sensor records fill the link: the
     * modem's buffer then delays every answer by more than a second and commands are lost.
     * Flight phases already send few records and are not paced. */
    bool paced=p==PORT_RADIO && !ATLAS_GROUND && phase==CALIBRATION;
    if (paced) {
        uint32_t elapsed=now-pace_at; pace_at=now;
        if (elapsed>250u) elapsed=250u;
        pace_credit+=elapsed*PACE_BYTES_PER_S;                 /* Byte-milliseconds. */
        if (pace_credit>250u*PACE_BYTES_PER_S) pace_credit=250u*PACE_BYTES_PER_S;
        if (pace_credit<250u*1000u) return;                   /* Not yet enough for a typical record (about 150 to 250 bytes). */
    }
    for (unsigned n = 0; n < KIND_COUNT+FIRST; n++) {
        bool first=n<FIRST;
        Kind k=first ? priority[n] : (Kind)((cursor[ch]+n-FIRST)%KIND_COUNT);
        bool session=k==HIL_TELEMETRY || k==ROLL_CONTROL || k==SERVO_OUTPUT;
        if (first && n>=SESSION_FIRST && n<STATUS_FIRST && !hil) continue;
        if (first && n>=STATUS_FIRST && phase!=CALIBRATION) continue;
        unsigned period = interval(phase, k);
        if (hil && k!=HIL_STATUS && !session && period>1) period=1000;
        if (hil && session) period=200;
        if (first && n>=STATUS_FIRST && period>1) period=1000;
        if (paced && (k==HIL_STATUS || (hil && session))) period=400;
        if (!period || now - last_at[ch][k] < period) {
            continue;
        }
        Record r;
        if (!read_latest(k, &r) || r.sequence == last_sent[ch][k]) {
            continue;
        }
        /* A phase change must not cause pre-transition fixes to look current. */
        if (r.phase != phase && k != BOOT && k != APOGEE_REPORT) {
            continue;
        }
        if (k == GNSS && phase != CALIBRATION && phase != ON_PAD) {
            const uint8_t *pvt = r.pvt;
            r.kind = phase == LANDED ? LOCATION : NAV_TRACK;
            r.value[0] = pvt[20];
            r.value[1] = gnss_fix_3d(pvt);
            r.value[2] = pvt[23];
            const unsigned offset[] = {28, 24, 36, 48, 52, 56};
            for (unsigned j = 0; j < 6; j++) {
                r.value[3 + j] = (int32_t)read_u32le(pvt + offset[j]);
            }
        } else if (k == PRESSURE && airborne(phase)) {
            r.kind = HEIGHT;
            r.value[0] = r.value[7];
            r.value[1] = r.value[8];
        }
        memcpy(data, "D1,", 3);
        if (!record_csv(&r, data + 3, sizeof data - 3)) {
            continue;
        }
        size_t size = frame_encode(data, encoded, sizeof encoded);
        if (size && serial_write(p, (uint8_t *)encoded, size)) {
            if (!first) cursor[ch] = (k + 1) % KIND_COUNT;
            last_at[ch][k] = now;
            last_sent[ch][k] = r.sequence;
            if (paced) pace_credit-=(uint32_t)size*1000u<pace_credit ? (uint32_t)size*1000u : pace_credit;
        }
        break;
    }
}
static void receive(Port p) {
    unsigned i = index_for(p);
    uint8_t b;
    static uint32_t last_modem_byte;
    static uint32_t last_byte[2], drops[2], frame_start[2];
    uint32_t lost = serial_drops(p);
    if (lost != drops[i]) {
        discard_partial(p,i);
        drops[i] = lost;
    }
    uint32_t received_ms;
    for (unsigned n = 0; n < 512 && serial_pop_timed(p, &b, &received_ms); n++) {
        lost=serial_drops(p);
        if (lost!=drops[i]) {
            discard_partial(p,i); drops[i]=lost;
            continue;
        }
        /* A scheduler stall can put both sides of a wire gap in the ring or
         * split a contiguous frame across separate polls. Use arrival times. */
        if (input[i].collecting && received_ms - last_byte[i] > 250) {
            discard_partial(p, i);
        }
        last_byte[i] = received_ms;
        if (p == PORT_RADIO) {
            if (modem.used && received_ms - last_modem_byte > 150) {
                modem.used = 0;
            }
            int32_t metrics[7];
            bool ready;
            if (modem_byte(&modem, b, &ready, metrics)) {
                last_modem_byte = received_ms;
                if (ready) {
                    Record r = {.kind = RADIO_METRICS};
                    memcpy(r.value, metrics, sizeof metrics);
                    publish(&r);
                }
                continue;
            }
        }
        if (b == '@') frame_start[i] = received_ms;
        const char *payload = frame_read(&input[i], b);
        if (!payload) {
            continue;
        }
        lost=serial_drops(p);
        if (lost!=drops[i]) {
            discard_partial(p,i); drops[i]=lost;
            continue;
        }
        /* Maintenance frames terminate on this board's physical USB port. */
        if (p == PORT_USB && !strcmp(payload, ATLAS_GROUND ? "U1,DFU,GROUND" : "U1,DFU,FLIGHT")) {
            if ((uint32_t)uptime_ms() - frame_start[i] < 1000U) dfu_request();
            continue;
        }
        Command command;
        if (command_parse(payload, &command) &&
            (uint32_t)((uint32_t)uptime_ms() - frame_start[i]) >= 1000 &&
            command.action != CMD_PYRO_DISARM && command.action != CMD_HIL_STOP) {
            char answer[48];
            snprintf(answer,sizeof answer,"A1,%" PRIu32 ",EXPIRED",command.id);
            queue_frame(p,answer);
            continue;
        }
        if (ATLAS_GROUND) {
            bridge_frame(p, payload);
        } else {
            vehicle_command(p, payload);
        }
    }
}
void transport_health(Record *r) {
    r->value[3] = (int32_t)serial_drops(PORT_GNSS);
    r->value[4] = (int32_t)serial_drops(PORT_RADIO);
    r->value[5] = (int32_t)serial_drops(PORT_USB);
    r->value[6] = (int32_t)(input[0].errors + input[1].errors);
    r->value[7] = (int32_t)lost_tx[0];
    r->value[11] = (int32_t)lost_tx[1];
}
void link_poll(uint32_t now) {
    static uint32_t last_bridge = 0;
    serial_rearm();
    receive(PORT_RADIO);
    receive(PORT_USB);
    if (!ATLAS_GROUND) camera_poll(now);
    drain(PORT_RADIO);
    drain(PORT_USB);
    if (!ATLAS_GROUND) {
        send_sample(PORT_RADIO, now);
        send_sample(PORT_USB, now);
        return;
    }
    if (now - last_bridge >= 1000 && !outbox[1].n && serial_writable(PORT_USB)) {
        Record metrics;
        int32_t rssi = -1;
        if (read_latest(RADIO_METRICS, &metrics) && uptime_ms() - metrics.uptime_ms < 5000) {
            rssi = metrics.value[0];
        }
        snprintf(data, sizeof data,
                 "G1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%d,%" PRId32,
                 bridge_rx_frames(), input[0].errors, lost_tx[1], ground_log_drops(),
                 sd_is_open(), rssi);
        size_t bytes = frame_encode(data, encoded, sizeof encoded);
        if (bytes && serial_write(PORT_USB, (uint8_t *)encoded, bytes)) {
            last_bridge = now;
        }
    }
}
