#pragma once
#include "eskf.h"
typedef struct {
    float acceleration_ned[3], angular_rate[3], angular_acceleration[3];
    float previous_rate[3];
    uint32_t previous_us;
    bool have_previous, angular_acceleration_valid;
} Kinematics;
/* NED linear acceleration; angular vectors in estimator X-nose body coordinates. */
void kinematics_update(Kinematics *out,const EskfState *state,const float gyro[3],
                       const float force[3],uint32_t time_us,bool valid);
/* Spherical NED: radius, azimuth N->E, elevation toward Up; radians.
 * At zero radius the angles are undefined and the function returns false. */
bool kinematics_polar(const float vector[3],float polar[3]);
