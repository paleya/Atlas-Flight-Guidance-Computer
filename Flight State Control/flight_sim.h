#pragma once
#include "phase.h"
/* Simulated flight on the bench (ATLAS_FLIGHT_SIM, test images only; NOT FOR FLIGHT).
 * A vertical flight is computed on the board and given to the real phase machine in place of
 * pressure, GNSS and estimator motion, so the firmware itself goes Calibration -> On-Pad ->
 * Boost -> Coast -> Apogee -> Descent -> Landed while the rocket sits still. During the
 * simulated coast the real roll law runs on the real roll gyro with the simulated speed and
 * height, so turning the rocket by hand moves the tabs.
 * Deployment is disarmed and inhibited from the request until the next power-on; the request is
 * refused while armed. Everything recorded in that boot is a simulated flight.
 * Built without ATLAS_FLIGHT_SIM, the request answers UNSUPPORTED and the hooks do nothing. */
const char *flight_sim_request(void);
bool flight_sim_active(void);
/* Motion task, every IMU sample: replace the estimator's flight evidence. */
void flight_sim_motion(FlightMotion *motion);
/* Environment task, every pressure sample: replace pressure and the GNSS fix. True when replaced. */
bool flight_sim_environment(uint64_t now_ms, int32_t *pressure_pa, Record *fix);
/* True when the simulation wants the On-Pad request made now (rocket still, a few seconds in). */
bool flight_sim_wants_pad(void);
/* Roll control: simulated height above the pad (m) and upward speed (m/s). False when inactive. */
bool flight_sim_control(float *height_m, float *up_m_s);
enum { FLIGHT_SIM_PAD_MSL_M = 300 };
