#include "roll.h"
#include "cfd.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"roll line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b))<(t))
typedef struct { float moment, h, v, gain, damping; RollModelResult result; } Model;
static RollModelResult inverse(void *p,float moment,float h,float v,float *fin) {
    Model *m=p; m->moment=moment; m->h=h; m->v=v; *fin=moment/m->gain; return m->result;
}
static float damping(void *p,float h,float v,float rate) { (void)h; (void)v; (void)rate; return ((Model *)p)->damping; }
static void configured(RollController *c,Model *m) {
    RollConfig cfg; roll_default_config(&cfg); cfg.model=m; cfg.inverse=inverse;
    for (unsigned i=0;i<4;i++) cfg.channel[i].direction=i&1 ? -1 : 1;
    roll_init(c,&cfg); CHECK(roll_config_valid(&cfg));
    float ref[4]={1,0,0,0}; CHECK(roll_set_reference(c,ref));
}
static RollInput input(uint32_t us) {
    return (RollInput){.time_us=us,.state={.q={1,0,0,0},.v={0,0,-100},.p={0,0,-200}},
        .valid=true,.pad_armed=true,.axial_specific_force=3.0f*ESKF_GRAVITY};
}
static void neutral(const RollController *c);
static void launch(RollController *c,RollInput *u) {
    roll_step(c,u);
    for (unsigned i=1;i<=21;i++) { u->time_us+=1042u; roll_step(c,u); }
    CHECK(c->output.phase==ROLL_BOOST);
    neutral(c);
    u->burnout=true; u->time_us+=1042; roll_step(c,u); u->burnout=false;
}
static void neutral(const RollController *c) {
    CHECK(!c->output.active && c->integral==0.0f);
    for (unsigned i=0;i<4;i++) CHECK(c->output.pwm_us[i]==1520 && c->output.servo[i]==0.0f);
}
static void angles(void) {
    /* Exactly vertical: body X aligned with NED -Z, then body roll by 0.4rad. */
    float pitch[3]={0,ROLL_PI*0.5f,0}, twist[3]={0.4f,0,0}, q[4], ref[4], r[4], e;
    eskf_exp(pitch,q); eskf_exp(twist,r); eskf_multiply(q,r,ref);
    CHECK(roll_error(q,ref,&e)); NEAR(e,0.4f,1e-6f);
    for (unsigned i=0;i<4;i++) ref[i]=-ref[i];
    CHECK(roll_error(q,ref,&e)); NEAR(e,0.4f,1e-6f);
    for (unsigned i=0;i<4;i++) q[i]=-2.0f*q[i];
    CHECK(roll_error(q,ref,&e)); NEAR(e,0.4f,1e-6f);
    float identity[4]={1,0,0,0}, antipodal_swing[4]={0,0,1,0};
    CHECK(!roll_error(identity,antipodal_swing,&e));
    twist[0]=1.9f*ROLL_PI; eskf_exp(twist,ref);
    CHECK(roll_error(identity,ref,&e)); NEAR(e,-0.1f*ROLL_PI,1e-6f);
    twist[0]=0.3f; eskf_exp(twist,ref); NEAR(roll_euler(ref),0.3f,1e-6f);
}
static void launch_and_flight(void) {
    Model m={.gain=10.0f}; RollController c; configured(&c,&m);
    RollInput u=input(UINT32_MAX-5000u); roll_step(&c,&u); neutral(&c);
    /* A brief drop resets the continuous threshold interval, including wrap. */
    for (unsigned i=0;i<19;i++) { u.time_us+=1042; roll_step(&c,&u); CHECK(c.output.phase==ROLL_PAD); }
    u.time_us+=1042; u.axial_specific_force=ESKF_GRAVITY; roll_step(&c,&u);
    u.axial_specific_force=3.0f*ESKF_GRAVITY;
    uint32_t began=u.time_us+1042;
    for (unsigned i=0;i<21;i++) {
        u.time_us+=1042; roll_step(&c,&u);
        CHECK(c.output.phase==((u.time_us-began<20000) ? ROLL_PAD : ROLL_BOOST));
    }
    neutral(&c); /* Boost always locks all four fins at neutral. */
    u.state.v[2]=-10; u.time_us+=1042; roll_step(&c,&u); neutral(&c);
    u.state.v[2]=-100; u.burnout=true; u.time_us+=1042; roll_step(&c,&u);
    CHECK(c.output.active && c.output.phase==ROLL_COAST);
    u.state.v[2]=-5; u.time_us+=1042; roll_step(&c,&u); neutral(&c);
    CHECK(c.output.phase==ROLL_APOGEE_DESCENT);
    u.state.v[2]=-100; u.time_us+=1042; roll_step(&c,&u); neutral(&c);
    /* No premature terminal latch while clearing the rail with vD near zero. */
    configured(&c,&m); u=input(0); u.state.v[2]=0; launch(&c,&u); neutral(&c);
    u.state.v[2]=-20; u.time_us+=1042; roll_step(&c,&u); CHECK(c.output.active);
}
static void controller(void) {
    Model m={.gain=100.0f}; RollController c; configured(&c,&m);
    RollInput u=input(100); launch(&c,&u);
    float twist[3]={0.1f,0,0}, ref[4]; eskf_exp(twist,ref); CHECK(roll_set_reference(&c,ref));
    u.gyro_x_rad_s=0.25f; u.state.bg[0]=0.05f;
    u.time_us+=1042; roll_step(&c,&u);
    NEAR(c.output.error_rad,0.1f,1e-6f); NEAR(c.output.rate_rad_s,0.2f,1e-6f);
    NEAR(c.output.acceleration_rad_s2,14.4f-3.84f,2e-6f);
    NEAR(m.moment,0.18f*(14.4f-3.84f)*0.25f,1e-6f);
    NEAR(c.output.servo[0],-c.output.servo[1],1e-6f);
    c.config.single_fin=false; c.config.damping=damping; m.damping=-0.2f;
    u.time_us+=1042; roll_step(&c,&u); NEAR(m.moment,c.output.inertia*c.output.acceleration_rad_s2+0.2f,1e-6f);
    u.state.p[2]=-3000; u.state.v[2]=-400; u.time_us+=1042; roll_step(&c,&u);
    CHECK(c.output.altitude_input_m==2200.0f && c.output.speed_input_m_s==320.0f);
    CHECK(c.output.inhibit&ROLL_INHIBIT_ENVELOPE); neutral(&c);
    u.state.p[2]=-200; u.state.v[2]=-400; u.time_us+=1042; roll_step(&c,&u);
    CHECK(c.output.inhibit&ROLL_INHIBIT_ENVELOPE); neutral(&c);
    u.state.p[2]=1; u.state.v[2]=-100; u.time_us+=1042; roll_step(&c,&u);
    CHECK(c.output.inhibit&ROLL_INHIBIT_ENVELOPE); neutral(&c);
    u.state.p[2]=-200;
    c.config.inertia_wet=0.2f; c.config.inertia_dry=0.1f; c.config.burn_s=0.1f;
    c.elapsed_launch_s=0.05f-0.001042f; u.time_us+=1042; roll_step(&c,&u); NEAR(c.output.inertia,0.15f,1e-6f);
    c.elapsed_launch_s=0.2f; u.time_us+=1042; roll_step(&c,&u);
    NEAR(c.output.inertia,0.1f,1e-6f); CHECK(c.output.phase==ROLL_COAST);
}
static void actuator(void) {
    Model m={.gain=0.001f}; RollController c; configured(&c,&m);
    RollInput u=input(100); launch(&c,&u);
    float ref[4], twist[3]={0.1f,0,0}; eskf_exp(twist,ref); roll_set_reference(&c,ref);
    c.integral=0.2f; c.config.ki=1.0f;
    u.time_us+=1042; roll_step(&c,&u);
    CHECK(c.output.saturated && c.integral==0.2f);
    NEAR(c.output.clamped[0],30.0f*ROLL_DEG,1e-6f);
    NEAR(c.output.servo[0],6.98f*0.001042f,1e-6f);
    float previous=c.output.servo[0]; c.config.slew_rad_s=7.85f;
    u.time_us+=1000; roll_step(&c,&u); NEAR(c.output.servo[0]-previous,0.00785f,1e-6f);
    /* One asymmetric linkage alone hits the positive pulse limit at +48deg. */
    m.gain=10.0f; c.config.channel[3].direction=1; c.config.channel[3].linkage=100.0f;
    u.time_us+=1000; roll_step(&c,&u);
    CHECK(c.output.saturated && c.integral==0.2f);
    NEAR(c.output.clamped[3],48.0f*ROLL_DEG,1e-6f);
    for (unsigned i=0;i<150;i++) { u.time_us+=1000; roll_step(&c,&u); }
    CHECK(c.output.pwm_us[3]==2000);
    c.config.channel[3].linkage=1.0f; c.config.channel[3].trim_rad=0.1f;
    u.time_us+=1000; roll_step(&c,&u); CHECK(!c.output.saturated && c.integral>0.2f);
    c.config.integral_limit=0.20015f; u.time_us+=1000; roll_step(&c,&u); CHECK(c.integral==c.config.integral_limit);
    /* Disarming bypasses trim and slew and clears output memory immediately. */
    u.valid=false; u.time_us+=1000; roll_step(&c,&u); neutral(&c);
    u.valid=true; u.time_us+=5000; roll_step(&c,&u); neutral(&c); CHECK(c.output.inhibit&ROLL_INHIBIT_TIME);
    c.config.channel[2].direction=0; u.time_us+=1000; roll_step(&c,&u); neutral(&c);
    CHECK(c.output.inhibit&ROLL_INHIBIT_CONFIG);
    c.config.channel[2].direction=1; m.result=ROLL_MODEL_DOMAIN;
    u.time_us+=1000; roll_step(&c,&u); neutral(&c); CHECK(c.output.inhibit&ROLL_INHIBIT_MODEL);
    m.result=ROLL_MODEL_OK; u.state.q[0]=NAN; u.time_us+=1000; roll_step(&c,&u); neutral(&c);
    RollConfig cfg; roll_default_config(&cfg); CHECK(!roll_config_valid(&cfg));
    cfg=c.config; cfg.burn_s=0; cfg.inertia_dry=0.1f; CHECK(!roll_config_valid(&cfg));
    cfg=c.config; cfg.ki=173.0f; CHECK(!roll_config_valid(&cfg));
}
static void inversion(void) {
    float linear[5]={0.2f,-2,0,0,0}, angle;
    CHECK(cfd_inverse_polynomial(linear,-9.8f,-30,30,&angle)==ROLL_MODEL_OK); NEAR(angle,5.0f,1e-5f);
    CHECK(cfd_inverse_polynomial(linear,100,-30,30,&angle)==ROLL_MODEL_LIMITED && angle==-30.0f);
    float cubic[5]={0,-3,0,1,0};
    CHECK(cfd_inverse_polynomial(cubic,0,-2,2,&angle)==ROLL_MODEL_NONMONOTONIC);
    float quartic[5]={0,1,-1.5f,0,0.25f};
    CHECK(cfd_inverse_polynomial(quartic,0,0,2,&angle)==ROLL_MODEL_NONMONOTONIC);
    quartic[1]=5;
    CHECK(cfd_inverse_polynomial(quartic,cfd_polynomial(quartic,0.7f),0,2,&angle)==ROLL_MODEL_OK);
    NEAR(angle,0.7f,1e-6f);
    float c[5]; CHECK(cfd_my_coefficients(200,700,c));
    CHECK(cfd_inverse_polynomial(c,cfd_polynomial(c,12.0f),1,30,&angle)==ROLL_MODEL_OK); NEAR(angle,12,2e-5f);
    CHECK(cfd_my_coefficients(50,700,c));
    CHECK(cfd_inverse_polynomial(c,0,0,30,&angle)==ROLL_MODEL_NONMONOTONIC);
    FinCfd model; cfd_defaults(&model);
    CHECK(cfd_roll_inverse(&model,0,200,200,&angle)==ROLL_MODEL_NOT_READY);
    model.have_pad_msl=true; model.pad_msl_m=500;
    CHECK(cfd_roll_inverse(&model,0,1000,200,&angle)==ROLL_MODEL_DOMAIN);
    CHECK(cfd_roll_inverse(&model,0,100,20,&angle)==ROLL_MODEL_DOMAIN);
    CHECK(cfd_roll_inverse(&model,0,200,200,&angle)==ROLL_MODEL_OK);
    CHECK(angle==0.0f); /* A nonzero raw intercept never commands fin motion at zero demand. */
}
static void mirrored_flight(void) {
    FinCfd model={.have_pad_msl=true,.pad_msl_m=100.0f};
    const float speeds[]={50,100,150,200,250,300,320};
    const float altitudes[]={100,700,1400};
    const float moments[]={0,0.0001f,0.02f,0.2f,2,10000};
    unsigned valid=0,rejected=0;
    for (unsigned v=0;v<7;v++) for (unsigned h=0;h<3;h++) for (unsigned m=0;m<6;m++) {
        float pos=0,neg=0,hil=0;
        RollModelResult p=cfd_roll_inverse(&model,moments[m],altitudes[h]-100,speeds[v],&pos);
        RollModelResult n=cfd_roll_inverse(&model,-moments[m],altitudes[h]-100,speeds[v],&neg);
        RollModelResult b=cfd_roll_inverse_msl(NULL,-moments[m],altitudes[h],speeds[v],&hil);
        CHECK(p==n && n==b);
        if (p==ROLL_MODEL_OK || p==ROLL_MODEL_LIMITED) {
            valid++; CHECK(pos>=0 && neg<=0 && pos==-neg && neg==hil);
            CHECK(pos<=30*ROLL_DEG);
            if (!m) CHECK(pos==0);
            else if (p==ROLL_MODEL_OK) {
                float c[5]; CHECK(cfd_my_coefficients(speeds[v],altitudes[h],c));
                NEAR(fabsf(cfd_polynomial(c,pos/ROLL_DEG)-c[0]),moments[m],0.0001f);
            }
        } else { rejected++; CHECK(p==ROLL_MODEL_NONMONOTONIC); }
    }
    CHECK(valid && rejected); /* Includes low-speed ambiguous curves, rejected for either sign. */
    float angle;
    CHECK(cfd_roll_inverse(&model,-0.2f,0,321,&angle)==ROLL_MODEL_DOMAIN);
    CHECK(cfd_roll_inverse(&model,-0.2f,-1,200,&angle)==ROLL_MODEL_DOMAIN);
    CHECK(cfd_roll_inverse(&model,-0.2f,1301,200,&angle)==ROLL_MODEL_DOMAIN);
    CHECK(cfd_roll_inverse(&model,-0.2f,0,NAN,&angle)==ROLL_MODEL_INVALID);
    model.pad_msl_m=NAN;
    CHECK(cfd_roll_inverse(&model,-0.2f,0,200,&angle)==ROLL_MODEL_INVALID);
    /* Exercise the actual flight inverse through the complete four-fin controller.
     * Opposite error/rate histories must mirror each channel about neutral. */
    model.pad_msl_m=500;
    RollConfig cfg; roll_default_config(&cfg); cfg.inverse=cfd_roll_inverse; cfg.model=&model;
    for (unsigned i=0;i<4;i++) cfg.channel[i].direction=i&1 ? -1 : 1;
    RollController positive,negative; roll_init(&positive,&cfg); roll_init(&negative,&cfg);
    const float ref[4]={1,0,0,0}; roll_set_reference(&positive,ref); roll_set_reference(&negative,ref);
    RollInput a=input(100),b=a;
    a.use_flight_phase=b.use_flight_phase=true; a.flight_phase=b.flight_phase=ROLL_COAST;
    a.state.v[2]=b.state.v[2]=-200;
    const float ar[3]={0.02f,0,0},br[3]={-0.02f,0,0};
    eskf_exp(ar,a.state.q); eskf_exp(br,b.state.q);
    a.gyro_x_rad_s=0.01f; b.gyro_x_rad_s=-0.01f;
    for (unsigned i=0;i<100;i++) {
        a.time_us+=1042; b.time_us+=1042;
        roll_step(&positive,&a); roll_step(&negative,&b);
        if (!i) continue;
        CHECK(positive.output.active && negative.output.active);
        CHECK(positive.output.fin_rad==-negative.output.fin_rad);
        for (unsigned j=0;j<4;j++) {
            NEAR(positive.output.servo[j],-negative.output.servo[j],1e-7f);
            CHECK(positive.output.pwm_us[j]+negative.output.pwm_us[j]==3040);
        }
    }
    CHECK(positive.output.pwm_us[0]<1520 && negative.output.pwm_us[0]>1520);
}
static void closed_loop(void) {
    Model m={.gain=10.0f}; RollController c; configured(&c,&m);
    RollInput u=input(0); launch(&c,&u);
    float angle=0.2f, rate=0.0f;
    uint32_t start=u.time_us, previous=start;
    for (unsigned i=1;i<=1920;i++) {
        u.time_us=start+i*3125u/3u;
        float dt=(float)(u.time_us-previous)*1.0e-6f; previous=u.time_us;
        float rotation[3]={angle,0,0}; eskf_exp(rotation,u.state.q);
        u.gyro_x_rad_s=rate+0.05f; u.state.bg[0]=0.05f;
        roll_step(&c,&u); CHECK(c.output.active);
        /* Independent rigid-body plant with mirrored mounting directions. */
        float moment=0.0f;
        for (unsigned fin=0;fin<4;fin++) moment+=m.gain*c.output.servo[fin]*(float)c.config.channel[fin].direction;
        rate+=moment/0.18f*dt; angle+=rate*dt;
        CHECK(isfinite(angle) && fabsf(angle)<0.21f && fabsf(rate)<3.0f);
    }
    CHECK(fabsf(angle)<0.0001f && fabsf(rate)<0.001f);
}
static void cfd_closed_loop(void) {
    /* Nonlinear supplied forward loads, 333 Hz pulse hold and integer PWM
     * quantization close the loop around the production flight inverse. This
     * validates the approved mirrored plant assumption, not real aerodynamics. */
    const float speeds[]={150.0f,200.0f,300.0f};
    for (unsigned speed=0;speed<3;speed++) for (int sign=-1;sign<=1;sign+=2) {
        FinCfd model={.have_pad_msl=true,.pad_msl_m=100.0f};
        RollConfig cfg; roll_default_config(&cfg); cfg.inverse=cfd_roll_inverse; cfg.model=&model;
        for (unsigned j=0;j<4;j++) cfg.channel[j].direction=j&1 ? -1 : 1;
        RollController c; roll_init(&c,&cfg);
        float pitch[3]={0.0f,ROLL_PI*0.5f,0.0f},reference[4]; eskf_exp(pitch,reference);
        CHECK(roll_set_reference(&c,reference));
        RollInput u=input(0); u.use_flight_phase=true; u.flight_phase=ROLL_COAST;
        u.state.p[2]=-600.0f; u.state.v[2]=-speeds[speed]; u.state.bg[0]=0.05f;
        float angle=(float)sign*0.25f,rate=(float)sign*0.5f,baseline[6];
        CHECK(cfd_loads(0.0f,speeds[speed],700.0f,baseline,baseline+3));
        uint16_t pulse[4]={1520,1520,1520,1520};
        uint32_t previous=0,next_frame=3003;
        for (unsigned i=0;i<=4800;i++) {
            u.time_us=i*3125u/3u;
            float dt=(float)(u.time_us-previous)*1e-6f; previous=u.time_us;
            float twist[3]={angle,0,0},q[4]; eskf_exp(twist,q); eskf_multiply(reference,q,u.state.q);
            u.gyro_x_rad_s=rate+u.state.bg[0];
            roll_step(&c,&u);
            if (i) CHECK(c.output.active);
            if (u.time_us>=next_frame) {
                for (unsigned j=0;j<4;j++) pulse[j]=c.output.pwm_us[j];
                next_frame+=3003;
            }
            float moment=0.0f;
            for (unsigned j=0;j<4;j++) {
                float deg=((float)pulse[j]-1520.0f)*0.1f*(float)cfg.channel[j].direction;
                CHECK(fabsf(deg)<=30.001f);
                float load[6]; CHECK(cfd_loads(fabsf(deg)*ROLL_DEG,speeds[speed],700.0f,load,load+3));
                moment+=copysignf(fabsf(load[4]-baseline[4]),deg);
            }
            rate+=moment/0.18f*dt; angle+=rate*dt;
            CHECK(isfinite(angle) && fabsf(angle)<0.4f && fabsf(rate)<4.0f);
        }
        CHECK(fabsf(angle)<0.5f*ROLL_DEG && fabsf(rate)<0.1f);
        u.flight_phase=ROLL_APOGEE_DESCENT; u.time_us+=1042; roll_step(&c,&u); neutral(&c);
    }
}
int main(void) {
    angles(); launch_and_flight(); controller(); actuator(); inversion(); mirrored_flight(); closed_loop(); cfd_closed_loop();
    puts("Quaternion control, flight gating, 960Hz timing, four-fin allocation and CFD inversion passed");
    return 0;
}
