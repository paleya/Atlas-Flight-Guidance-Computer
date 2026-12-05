#pragma once
#include "roll.h"
/* Attitude + ADRC roll law with CFD fin allocation (Control Algorithm/adrc, from the
 * fin-tab-control work) behind the RollController interface. Used by the HIL path only when
 * ATLAS_HIL_ADRC is set; the flight path keeps roll_step().
 *
 * The firmware's gates stay: estimate validity, sample timing, configuration, reference, coast
 * phase and the speed/altitude envelope. Inside them the law runs at its design rate (100 Hz)
 * and the last servo command is held between its steps.
 * closed_loop: cancel the observer's disturbance estimate. Only meaningful when the fins act on
 * what the sensor reads (simulated plant); false for hand-imposed motion.
 * angle_hold: false = the test-flight law, stop the roll (rate command 0; the reported roll error
 * is for display only). true = stop the roll, then hold the reference angle. */
void roll_adrc_init(RollController *controller, const RollConfig *config, bool closed_loop, bool angle_hold);
void roll_adrc_step(RollController *controller, const RollInput *input);
/* The law keeps one set of state. It belongs to the controller last given to roll_adrc_init();
 * a step for any other controller holds neutral (configuration inhibit) until that controller
 * is initialised again. The flight path re-initialises after a HIL session has used the law. */
bool roll_adrc_owns(const RollController *controller);
/* Height of the pad above mean sea level, added to the estimate's height above the pad for the
 * CFD model. Unknown: the law holds neutral (model inhibit), as roll_step() does. A HIL session
 * gives heights above mean sea level directly; roll_adrc_init() therefore sets "known, 0". */
void roll_adrc_pad_msl(bool known, float pad_msl_m);
/* Rate-only sessions: accept sample intervals up to 20 ms (a missed sample) instead of
 * inhibiting on any interval outside 0.5..1.5 ms. Cleared by roll_adrc_init(). */
void roll_adrc_ride_through(bool enabled);
/* Roll-rate dead zone for bench sessions, rad/s (0 = none, the law as designed). The rate given
 * to the law is reduced toward zero by this much, so gyro noise at rest commands nothing; the
 * reported rate stays the measured one. Cleared by roll_adrc_init().
 * Independently, the law always uses the mean of the gyro samples since its previous step
 * (960 Hz samples, 100 Hz law) instead of the latest single sample. */
void roll_adrc_rate_deadband(float rad_s);
/* Roll-rate multiplier for hand-rolled bench sessions (1 = none). A rocket turned by hand reaches
 * a few tens of deg/s; in flight the law works on hundreds. The rate given to the law is the
 * measured rate (after the dead zone) times this factor, so the unchanged law, airspeed and CFD
 * are exercised over their flight range. The reported rate stays the measured one.
 * Limited to 0.1..100. Cleared by roll_adrc_init(). */
void roll_adrc_rate_gain(float factor);
/* Display magnification of the tab angle for bench demonstrations (1 = none, up to 10). The
 * servos are driven to this many times the angle the law commands, so the motion can be seen by
 * eye. The session's travel cap stays the physical limit: the law's own limit becomes cap/factor
 * (a 30 deg cap with x3 leaves the law its 10 deg flight limit). The law's reported command
 * (fin angle, moment) is unchanged; the servo fields report the magnified angle.
 * Call after roll_adrc_init(), which clears it. */
void roll_adrc_output_gain(float factor);
/* Fixed roll rate for bench checks: when enabled the law is given this constant rate (rad/s,
 * positive = right-hand about the nose) and the gyro is ignored, so the tabs settle at one angle
 * and hold it. For checking the tab direction against a known sign, and for telling servo
 * jitter from control activity. The reported rate stays the measured one. Cleared by init. */
void roll_adrc_rate_fixed(bool enabled, float rad_s);
/* CFD roll moment of the applied deflections about the nose axis, N m (0 when neutral). */
float roll_adrc_moment(void);
/* Longest law step (estimate conversion, law, allocation, output map) since the last init,
 * microseconds from the core cycle counter; 0 when not built for the target. */
uint32_t roll_adrc_worst_us(void);
