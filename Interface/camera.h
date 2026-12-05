#pragma once
#include <stdint.h>

typedef enum { CAM_START, CAM_STOP, CAM_CONFIRM_STANDBY, CAM_CONFIRM_RECORDING } CameraRequest;
/* The radio task owns both the calibration requests and the RunCam UART service. */
const char *camera_request(CameraRequest request);
void camera_poll(uint32_t now);
