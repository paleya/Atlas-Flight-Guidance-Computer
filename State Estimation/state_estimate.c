/* hello_ins.c - minimal INSLIB example: fuse a stationary IMU with a
 * GNSS position fix and print the navigation solution. */
#include <math.h>
#include <stdio.h>

#include "ins.h"
#include "geodetic_toolbox.h"

int main(void)
{
    /* 1. The filter lives in one caller-owned struct. Zero it first. */
    ins_t ins = {0};

    /* Example data: a spot in Darmstadt, 190 m ellipsoidal. The
     * filter works in a local NED frame, this is where its origin sits. */
    // We need to set these coordinates to the launchpad location.
    const double lat = DEG2RAD(49.867378), lon = DEG2RAD(8.638174), h = 190.0;

    /* 2. Initial values and noise assumptions. Zeros pick sane consumer
     *    MEMS defaults, so we only set what we care about. The position fixes the
     *    local-frame origin (a coarse guess is fine - auto_init refines the
     *    solution from the first real fix).
     *    Initial position is has 5 m precision, initial velocity is zero
     *    with a precision of 1 m/s, initial roll/pitch/yaw is 5° deg precise.
     */
    ins_init_t init = {0};
    init.llh[0] = lat;
    init.llh[1] = lon;
    init.llh[2] = h;
    init.pos_init_stddev_m = 5.0f; /* [m]   trust the first fix ~5 m  */
    init.vel_init_stddev_mps = 1.0f; /* [m/s] trust in init. velocity */
    init.rpy_init_stddev_rad[0] = DEG2RAD(5.0f);
    init.rpy_init_stddev_rad[1] = DEG2RAD(5.0f);
    init.rpy_init_stddev_rad[2] = DEG2RAD(5.0f);

    /* 3. Options. auto_init lets the filter bootstrap its start time, level
     *    (roll/pitch) and position from the first coherent IMU+GNSS it sees.
     *    Everything left at 0 falls back to best-effort reasonable defaults.
     *    But check the details, often the default is not good enough.
     */
    ins_options_t opt = {0};
    opt.auto_init = true;

    if (ins_init(&ins, &init, &opt) != 0) {
        fprintf(stderr, "ins_init failed\n");
        return 1;
    }

    /* 4. Feed measurements. 100 Hz IMU for 10 s, a 1 Hz GNSS fix on top.
     *    At rest and level the accelerometer measures specific force
     *    f = -g: in body FRD (z down) that is +g pointing "up" == -z. */
    const float dt = 0.01f; /* 100 Hz */
    for (int k = 1; k <= 1000; ++k) {
        ins_time_us_t t_us = (ins_time_us_t)(1.0 * 1e6 * k * dt);

        ins_measurements_t m = {0};
        m.timestamp        = t_us;
        m.strapdown_dt_sec = dt;

        m.acc.is_valid = true;
        m.acc.data[0]  = 0.0f;
        m.acc.data[1]  = 0.0f;
        m.acc.data[2]  = -9.81f; /* specific force at rest, FRD */

        m.gyr.is_valid = true;
        m.gyr.data[0]  = 0.0f;
        m.gyr.data[1]  = 0.0f;
        m.gyr.data[2]  = 0.0f;

        /* GNSS once per second: position + a diagonal NED covariance
         * (here 1.5 m horizontal, 2.5 m vertical 1-sigma -> variance in m^2,
         * inside the 3D entry gate, see "Warm-up" below).
         * The fix goes in as the receiver reports it, latitude, longitude
         * and height, which is the form the filter fuses in. A source that
         * is natively ECEF converts once with ins_ecef_to_latlonh(). */
        if (k % 100 == 0) {
            m.gnss_pos.is_valid   = true;
            m.gnss_pos.llh[0]     = lat;
            m.gnss_pos.llh[1]     = lon;
            m.gnss_pos.llh[2]     = h;
            m.gnss_pos.Qll_ned[0] = 1.5f * 1.5f; /* var N */
            m.gnss_pos.Qll_ned[4] = 1.5f * 1.5f; /* var E */
            m.gnss_pos.Qll_ned[8] = 2.5f * 2.5f; /* var D */
        }

        ins_update(&ins, &m);
    }

    /* 5. Read the solution. */
    if (!ins_is_ready(&ins)) {
        printf("filter still warming up\n");
        return 0;
    }

    double llh[3];
    float  roll, pitch, yaw;
    ins_get_latlonh(&ins, llh); /* lat [rad], lon [rad], h over the ellipsoid */
    ins_get_rpy(&ins, &roll, &pitch, &yaw);

    printf("position : lat %.6f deg  lon %.6f deg  h %.1f m\n",
           RAD2DEG(llh[0]), RAD2DEG(llh[1]), llh[2]);
    printf("attitude : roll %.2f  pitch %.2f  yaw %.2f deg\n",
           RAD2DEG(roll), RAD2DEG(pitch), RAD2DEG(yaw));
    return 0;
}
