#include "kinematics.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"kinematics line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
int main(void) {
    Kinematics k={0}; EskfState x={.q={1,0,0,0},.bg={.1f,0,0},.ba={.2f,0,0}};
    float gyro[3]={.1f,0,0}, force[3]={.2f,0,-ESKF_GRAVITY};
    kinematics_update(&k,&x,gyro,force,UINT32_MAX-1000u,true);
    CHECK(fabsf(k.acceleration_ned[2])<1e-6f && k.angular_rate[0]==0 && !k.angular_acceleration_valid);
    uint32_t now=UINT32_MAX-1000u;
    for (unsigned n=0;n<200;n++) {
        now+=1042; gyro[0]+=2.0f*.001042f;
        kinematics_update(&k,&x,gyro,force,now,true);
    }
    CHECK(k.angular_acceleration_valid && fabsf(k.angular_acceleration[0]-2)<.001f);
    kinematics_update(&k,&x,gyro,force,now+5000,true); CHECK(!k.angular_acceleration_valid);
    kinematics_update(&k,&x,gyro,force,now+6000,false); CHECK(!k.have_previous);
    float pitch[3]={0,1.57079632679f,0}; eskf_exp(pitch,x.q);
    force[0]=ESKF_GRAVITY+.2f; force[2]=0;
    kinematics_update(&k,&x,gyro,force,now+7000,true);
    CHECK(fabsf(k.acceleration_ned[2])<1e-5f && fabsf(k.acceleration_ned[0])<1e-5f);
    float vector[3]={3,4,-12}, polar[3]; CHECK(kinematics_polar(vector,polar));
    CHECK(fabsf(polar[0]-13)<1e-6f && fabsf(polar[1]-.927295218f)<1e-6f);
    CHECK(fabsf(polar[2]-1.17600521f)<1e-6f);
    vector[0]=vector[1]=vector[2]=0; CHECK(!kinematics_polar(vector,polar));
    puts("NED kinematics, body angular acceleration and polar conventions passed");
}
