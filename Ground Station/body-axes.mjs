// Component-side view in the Atlas Sensor Orientation drawing. Each function
// takes sensor [x, y, z] and returns body [fin span, nose, fin normal].
function lsm6ToBody([x, y, z]) {
  return [-y, x, z];
}

function adxl375ToBody([x, y, z]) {
  return [y, -x, z];
}

function mmc5983ToBody([x, y, z]) {
  return [-x, -y, z];
}

const accelFields = ['ax_raw', 'ay_raw', 'az_raw'];
const gravity = 9.80665;

// Display projections of recorded measurements. The original record remains
// the source for storage, replay, bias subtraction and time differencing.
export function bodySensorReadings(latest) {
  const rows = [];
  function add(label, unit, sample, fields, toBody, scale = 1, zero = 0) {
    if (!sample)
      return;
    const values = fields.map(field => sample.v[field]);
    if (!values.every(Number.isFinite))
      return;
    const native = values.map(value => (value - zero) * scale);
    rows.push({label, unit, components: toBody(native), ms: sample.ms});
  }

  add('LSM6 specific force', 'm/s²', latest.lsm6, accelFields, lsm6ToBody, 0.000488 * gravity);
  add('ADXL375 specific force', 'm/s²', latest.adxl375, accelFields, adxl375ToBody, 0.049 * gravity);
  add('LSM6 angular velocity', '°/s', latest.angular, ['x_deg_s', 'y_deg_s', 'z_deg_s'], lsm6ToBody);
  add('LSM6 angular acceleration', latest.angular?.coarseTiming ? '°/s² (publication ms)' : '°/s²', latest.angular,
      ['x_deg_s2', 'y_deg_s2', 'z_deg_s2'], lsm6ToBody);
  add('LSM6 gyro bias', '°/s', latest.gyro_bias, ['gx_raw', 'gy_raw', 'gz_raw'], lsm6ToBody, 0.07);
  // The MMC5983MA encodes zero field at unsigned midscale. Center each native
  // channel before applying the mounting rotation and nominal µT/count scale.
  add('MMC5983 magnetic field', 'µT', latest.mmc5983, ['mx_raw', 'my_raw', 'mz_raw'],
      mmc5983ToBody, 100 / 16384, 131072);
  return rows;
}
