#include "kinematics.h"
#include <math.h>
void kinematics_update(Kinematics *k,const EskfState *x,const float gyro[3],const float force[3],uint32_t us,bool valid) {
    if (!valid) { k->have_previous=k->angular_acceleration_valid=false; return; }
    float r[3][3]; eskf_rotation(x->q,r);
    uint32_t elapsed=us-k->previous_us;
    k->angular_acceleration_valid=k->have_previous && elapsed>=500u && elapsed<=1500u;
    float dt=(float)elapsed*1e-6f;
    /* First-order 20 Hz derivative filter, actual sample dt. */
    float gain=k->angular_acceleration_valid ? dt/(0.007957747f+dt) : 0.0f;
    for (unsigned i=0;i<3;i++) {
        k->acceleration_ned[i]=i==2 ? ESKF_GRAVITY : 0.0f;
        for (unsigned j=0;j<3;j++) k->acceleration_ned[i]+=r[i][j]*(force[j]-x->ba[j]);
        k->angular_rate[i]=gyro[i]-x->bg[i];
        if (k->angular_acceleration_valid)
            k->angular_acceleration[i]+=gain*((k->angular_rate[i]-k->previous_rate[i])/dt-k->angular_acceleration[i]);
        else k->angular_acceleration[i]=0.0f;
        k->previous_rate[i]=k->angular_rate[i];
    }
    k->previous_us=us; k->have_previous=true;
}
bool kinematics_polar(const float v[3],float out[3]) {
    float horizontal=hypotf(v[0],v[1]); out[0]=hypotf(horizontal,v[2]);
    bool valid=isfinite(out[0]) && out[0]>1e-6f;
    out[1]=valid ? atan2f(v[1],v[0]) : 0.0f;
    out[2]=valid ? atan2f(-v[2],horizontal) : 0.0f;
    return valid;
}
