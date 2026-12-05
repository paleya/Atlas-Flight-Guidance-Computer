#pragma once
/* Per-vehicle bench calibration. Identity values are NOT measured calibration.
 * All vectors below use the ESKF body frame: X nose, Y reference fin, Z right-hand.
 * Offsets are subtracted AFTER chip mounting/scaling. Accelerometers: m/s^2;
 * magnetometer: microteslas. Scales/matrix entries are dimensionless.
 * Edit for the assembled flight unit, rebuild and reflash; no runtime persistence.
 * Raw logs remain in native chip counts and are never modified by this file. */
static const float atlas_lsm_accel_offset[3]={0.0f,0.0f,0.0f};
static const float atlas_lsm_accel_scale[3]={1.0f,1.0f,1.0f};
static const float atlas_adxl_accel_offset[3]={0.0f,0.0f,0.0f};
static const float atlas_adxl_accel_scale[3]={1.0f,1.0f,1.0f};
static const float atlas_mag_offset[3]={0.0f,0.0f,0.0f};
static const float atlas_mag_softiron[3][3]={
    {1.0f,0.0f,0.0f},{0.0f,1.0f,0.0f},{0.0f,0.0f,1.0f}};
static const float atlas_declination_rad=0.0f; /* East positive; zero = magnetic North. */
