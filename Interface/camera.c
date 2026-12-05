#include "camera.h"
#include "recorder.h"
#include "serial.h"
#include <string.h>

enum { POWER_BUTTON = 1u << 0, DIRECT_START = 1u << 6, DIRECT_STOP = 1u << 7 };
typedef enum { UNKNOWN, STANDBY, RECORDING } VideoMode;
typedef enum { OFFLINE, READY, PENDING, SENT, NEED_MODE, UNSUPPORTED, CONFIRMED } CameraStatus;
static bool queried, awaiting, connected, confirmed;
static uint8_t reply[5];
static unsigned used, features;
static uint32_t last_query, last_reply, mode_tx_failures;
static VideoMode assumed, manual, pending_mode;

static uint8_t checksum(const uint8_t *bytes, unsigned length) {
    uint8_t crc = 0;
    for (unsigned i = 0; i < length; i++) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; bit++)
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0xd5 : 0));
    }
    return crc;
}
static void receive_info(uint32_t now) {
    uint8_t byte;
    /* A new reply in this poll must not renew an already expired mode assumption. */
    if (connected && now - last_reply > 3000) {
        connected = false;
        confirmed = false;
        features = 0;
        assumed = manual = pending_mode = UNKNOWN;
    }
    if (now - last_query > 350) awaiting = false;
    for (unsigned n = 0; n < 64 && serial_pop(PORT_CAMERA, &byte); n++) {
        if (!awaiting || (!used && byte != 0xcc)) continue;
        reply[used++] = byte;
        if (used < sizeof reply) continue;
        if (reply[1] == 1 && checksum(reply, sizeof reply) == 0) {
            unsigned reported = read_u16le(reply + 2);
            if (reported != features) {
                assumed = pending_mode = UNKNOWN;
                confirmed = false;
            }
            features = reported;
            connected = true;
            last_reply = now;
            awaiting = false;
            used = 0;
        } else {
            /* A truncated frame can contain the header of the next response. */
            unsigned next = 1;
            while (next < sizeof reply && reply[next] != 0xcc) next++;
            used -= next;
            memmove(reply, reply + next, used);
        }
    }
}
static bool direct(VideoMode wanted) {
    return (features & (wanted == RECORDING ? DIRECT_START : DIRECT_STOP)) != 0;
}
static void settle_mode_write(void) {
    if (pending_mode == UNKNOWN) return;
    if (serial_tx_failures(PORT_CAMERA) != mode_tx_failures) {
        /* A partial or unconfirmed transmission may already have acted. An
         * idempotent command can retry, but another toggle would be ambiguous. */
        assumed = pending_mode = UNKNOWN;
    } else if (serial_writable(PORT_CAMERA)) {
        assumed = pending_mode;
        pending_mode = UNKNOWN;
    }
}
const char *camera_request(CameraRequest request) {
    if (current_phase() != CALIBRATION) return "STATE";
    settle_mode_write();
    if (!connected || (uint32_t)uptime_ms() - last_reply > 3000) return "NO_CAMERA";
    if (request == CAM_CONFIRM_STANDBY || request == CAM_CONFIRM_RECORDING) {
        if (pending_mode != UNKNOWN) return "CAM_BUSY";
        /* The operator can see the camera indicator at the workstation. */
        assumed = request == CAM_CONFIRM_RECORDING ? RECORDING : STANDBY;
        confirmed = true;
        manual = UNKNOWN;
        return "OK";
    }
    VideoMode wanted = request == CAM_START ? RECORDING : STANDBY;
    if (!direct(wanted)) {
        if (!(features & POWER_BUTTON)) return "UNSUPPORTED";
        if (assumed == UNKNOWN) return "CAM_MODE_UNKNOWN";
    }
    manual = wanted;
    return "QUEUED";
}
static CameraStatus recording_command(VideoMode wanted) {
    if (!connected) return OFFLINE;
    if (pending_mode != UNKNOWN) return PENDING;
    if (wanted == UNKNOWN || assumed == wanted) {
        if (confirmed) return CONFIRMED;
        return wanted == UNKNOWN ? READY : SENT;
    }
    uint8_t action = wanted == RECORDING ? 3 : 4;
    if (!direct(wanted)) {
        if (!(features & POWER_BUTTON)) return UNSUPPORTED;
        if (assumed == UNKNOWN) return NEED_MODE;
        action = 1;
    }
    uint8_t command[] = {0xcc, 0x01, action, 0};
    command[3] = checksum(command, 3);
    if (!serial_write(PORT_CAMERA, command, sizeof command)) return PENDING;
    mode_tx_failures = serial_tx_failures(PORT_CAMERA);
    pending_mode = wanted;
    confirmed = false;
    return PENDING;
}
void camera_poll(uint32_t now) {
    static Record previous;
    static bool published;
    static uint32_t last_status;
    settle_mode_write();
    receive_info(now);
    Phase stage = current_phase();
    VideoMode wanted = stage == CALIBRATION ? manual : stage == RECOVERED ? STANDBY : RECORDING;
    CameraStatus status = recording_command(wanted);
    if (!queried || now - last_query >= 1000) {
        const uint8_t info[] = {0xcc, 0x00, 0x60};
        if (serial_write(PORT_CAMERA, info, sizeof info)) {
            last_query = now;
            queried = awaiting = true;
            used = 0;
        }
    }
    Record record = {.kind = CAMERA_STATUS, .value = {connected, (int32_t)features, wanted, status, assumed}};
    if (!published || previous.phase != stage || now - last_status >= 2000 ||
        memcmp(previous.value, record.value, sizeof record.value) != 0) {
        publish(&record);
        previous = record;
        last_status = now;
        published = true;
    }
}
