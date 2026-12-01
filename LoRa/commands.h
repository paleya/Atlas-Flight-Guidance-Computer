#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef enum {
    CMD_TIME,
    CMD_PAD,
    CMD_ZERO,
    CMD_REFERENCE,
    CMD_SETUP,
    CMD_BEEP,
    CMD_RECOVER,
    CMD_CAMERA,
    CMD_PING, CMD_SERVO, CMD_INITIAL, CMD_PYRO_CONFIG, CMD_PYRO_ARM, CMD_PYRO_DISARM, CMD_PYRO_FIRE,
    CMD_HIL_START, CMD_HIL_SET, CMD_HIL_REFERENCE, CMD_HIL_KEEPALIVE, CMD_HIL_STOP, CMD_HIL_SCENARIO,
    CMD_SENSOR_CHECK,
    CMD_FLIGHT_SIM /* Test images only: start the simulated flight. */
} Action;
typedef struct {
    uint32_t id;
    Action action;
    uint64_t value;
    uint32_t duration;
    int32_t args[6];
} Command;
bool command_parse(const char *payload, Command *out);
