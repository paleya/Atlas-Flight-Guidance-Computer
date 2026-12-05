#include "roll.h"
#include "cfd.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"roll disturbance line %d: %s\n",__LINE__,#x); exit(1); } } while (0)

/* This extends the closed-loop plant in test_roll.c with external torque and
 * plant mismatch. Scenario values are exploratory, not flight measurements. */
typedef enum { CONSTANT, REVERSE, LIMITED, FULL_LIMIT, TRANSIENT } Disturbance;
typedef struct {
    const char *name;
    Disturbance disturbance;
    float speed, fin_limit_deg, effectiveness, inertia, servo_lag_s;
    float initial_angle, initial_rate;
} Scenario;
typedef struct {
    float rms_deg, early_mae_deg, tail_mae_deg, final_deg, peak_deg, peak_rate, saturation_s;
    float authority_s, slew_s, fin_travel_deg, peak_integral;
} Result;

/* An ideal 10 Hz recorder samples signed displacement from the true reference.
 * Bias and noise below affect only the recorded score. */
typedef struct {
    unsigned late_samples;
    double peak_deg;
    double late_clean, late_noise, late_negative_bias_noise, late_positive_bias_noise;
} Readout;

static double expected_abs_reading(double center_deg) {
    /* E|x + n| for uniform n in [-a, a], integrated exactly for each reading. */
    const double a=0.10;
    double magnitude=fabs(center_deg);
    if (magnitude>=a) return magnitude;
    return (center_deg*center_deg+a*a)/(2.0*a);
}

static void sample_readout(Readout *readout,uint32_t time_us,float true_deg) {
    if (time_us%100000u!=0) return;
    double angle=(double)true_deg;
    double magnitude=fabs(angle);
    if (magnitude>readout->peak_deg) readout->peak_deg=magnitude;
    if (time_us<=7000000u) return;
    ++readout->late_samples;
    readout->late_clean+=magnitude;
    readout->late_noise+=expected_abs_reading(angle);
    readout->late_negative_bias_noise+=expected_abs_reading(angle-0.20);
    readout->late_positive_bias_noise+=expected_abs_reading(angle+0.20);
}

static void check_readout(void) {
    Readout probe={0};
    sample_readout(&probe,7000000u,1.5f);   /* Included only in peak. */
    sample_readout(&probe,7050000u,15.0f);  /* Between recorder samples. */
    sample_readout(&probe,7100000u,0.0f);
    sample_readout(&probe,7200000u,0.25f);
    CHECK(probe.peak_deg==1.5 && probe.late_samples==2u);
    CHECK(probe.late_clean==0.25);
    CHECK(fabs(probe.late_noise-0.30)<1e-10);
    CHECK(fabs(probe.late_negative_bias_noise-0.2625)<1e-10);
    CHECK(fabs(probe.late_positive_bias_noise-0.65)<1e-10);
}

static float disturbance(Disturbance mode,float t) {
    switch (mode) {
        case CONSTANT: return 0.5f;
        case FULL_LIMIT: return 0.5f;
        case REVERSE: return t<4.0f ? 0.5f : -0.5f;
        /* Let I build under a modest torque, briefly demand more than the
         * 3-degree fin limit can supply, then reverse the disturbance. */
        case LIMITED: return t<3.0f ? 0.5f : t<3.4f ? 2.4f : -0.5f;
        case TRANSIENT: return 0.0f;
    }
    CHECK(false);
    return 0.0f;
}

static Result run(const Scenario *s,float ki,int sign,Readout *readout) {
    FinCfd model={.have_pad_msl=true,.pad_msl_m=100.0f};
    RollConfig cfg; roll_default_config(&cfg);
    cfg.inverse=cfd_roll_inverse; cfg.model=&model; cfg.ki=ki;
    cfg.fin_limit_rad=s->fin_limit_deg*ROLL_DEG;
    for (unsigned j=0;j<4;j++) cfg.channel[j].direction=j&1 ? -1 : 1;
    CHECK(roll_config_valid(&cfg));
    RollController c; roll_init(&c,&cfg);
    float pitch[3]={0.0f,ROLL_PI*0.5f,0.0f},reference[4];
    eskf_exp(pitch,reference); CHECK(roll_set_reference(&c,reference));
    RollInput u={.valid=true,.use_flight_phase=true,.flight_phase=ROLL_COAST};
    u.state.p[2]=-600.0f; u.state.v[2]=-s->speed; u.state.bg[0]=0.05f;

    float coeff[5]; CHECK(cfd_my_coefficients(s->speed,700.0f,coeff));
    coeff[0]=0.0f; /* Same neutral-relative positive branch as the existing plant. */
    float angle=(float)sign*s->initial_angle,rate=(float)sign*s->initial_rate;
    float physical_fin[4]={0}, travel=0.0f;
    uint16_t pulse[4]={1520,1520,1520,1520};
    uint32_t previous=0,next_frame=3003;
    float sum_sq=0.0f,total=0.0f,early_abs=0.0f,early_time=0.0f,tail_abs=0.0f,tail_time=0.0f;
    Result r={.peak_deg=fabsf(angle)/ROLL_DEG,.peak_rate=fabsf(rate)};
    if (readout) sample_readout(readout,0,angle/ROLL_DEG);

    /* A fixed, eight-second coast is a comparison window, not a trajectory. */
    for (unsigned i=0;i<=7680;i++) {
        u.time_us=i*3125u/3u;
        float dt=(float)(u.time_us-previous)*1.0e-6f; previous=u.time_us;
        float t=(float)u.time_us*1.0e-6f;
        float twist[3]={angle,0,0},q[4];
        eskf_exp(twist,q); eskf_multiply(reference,q,u.state.q);
        u.gyro_x_rad_s=rate+u.state.bg[0];
        float previous_integral=c.integral;
        roll_step(&c,&u);
        if (!i) { CHECK(!c.output.active); continue; }
        CHECK(c.output.active && !c.output.inhibit);
        CHECK(fabsf(c.integral)<=cfg.integral_limit+1e-6f);
        if (c.output.saturated) {
            CHECK(c.integral==previous_integral);
            r.saturation_s+=dt;
        }
        if (c.output.model_result==ROLL_MODEL_LIMITED) r.authority_s+=dt;
        bool slewing=false;
        for (unsigned j=0;j<4;j++)
            if (fabsf(c.output.clamped[j]-c.output.servo[j])>1e-6f) slewing=true;
        if (slewing) r.slew_s+=dt;
        r.peak_integral=fmaxf(r.peak_integral,fabsf(c.integral));
        if (u.time_us>=next_frame) {
            for (unsigned j=0;j<4;j++) pulse[j]=c.output.pwm_us[j];
            next_frame+=3003;
        }
        float moment=0.0f;
        for (unsigned j=0;j<4;j++) {
            CHECK(fabsf(c.output.servo[j])<=cfg.fin_limit_rad+1e-6f);
            /* Integer pulse hold and optional extra physical-servo lag. */
            float target_deg=((float)pulse[j]-1520.0f)*0.1f*(float)cfg.channel[j].direction;
            float alpha=s->servo_lag_s>0.0f ? fminf(dt/s->servo_lag_s,1.0f) : 1.0f;
            float before=physical_fin[j];
            physical_fin[j]+=alpha*(target_deg-physical_fin[j]);
            travel+=fabsf(physical_fin[j]-before)*0.25f;
            float fin_moment=fabsf(cfd_polynomial(coeff,fabsf(physical_fin[j])));
            moment+=s->effectiveness*copysignf(fin_moment,physical_fin[j]);
        }
        moment+=(float)sign*disturbance(s->disturbance,t);
        rate+=moment/s->inertia*dt; angle+=rate*dt;
        CHECK(isfinite(angle) && isfinite(rate));
        CHECK(fabsf(angle)<ROLL_PI); /* Preserve a meaningful unwrapped roll error. */
        float deg=angle/ROLL_DEG;
        if (readout) sample_readout(readout,u.time_us,deg);
        sum_sq+=deg*deg*dt; total+=dt;
        if (t>3.0f && t<=4.0f) { early_abs+=fabsf(deg)*dt; early_time+=dt; }
        if (t>7.0f) { tail_abs+=fabsf(deg)*dt; tail_time+=dt; }
        r.peak_deg=fmaxf(r.peak_deg,fabsf(deg));
        r.peak_rate=fmaxf(r.peak_rate,fabsf(rate));
    }
    CHECK(total>7.99f && early_time>0.99f && tail_time>0.99f);
    r.rms_deg=sqrtf(sum_sq/total); r.early_mae_deg=early_abs/early_time;
    r.tail_mae_deg=tail_abs/tail_time;
    r.final_deg=angle/ROLL_DEG; r.fin_travel_deg=travel;

    /* Loss of the eligible phase must clear even a nonzero integral. */
    u.flight_phase=ROLL_APOGEE_DESCENT; u.time_us+=1042; roll_step(&c,&u);
    CHECK(!c.output.active && c.integral==0.0f);
    for (unsigned j=0;j<4;j++) CHECK(c.output.pwm_us[j]==ROLL_NEUTRAL_US);
    return r;
}

int main(int argc,char **argv) {
    bool score_readout=argc==2 && strcmp(argv[1],"--readout")==0;
    if (argc!=1 && !score_readout) {
        fprintf(stderr,"Usage: roll_disturbance_tests [--readout]\n");
        return 2;
    }
    static const Scenario scenarios[]={
        {"constant", CONSTANT, 200,30,1.0f,0.18f,0,0,0},
        {"mismatch", CONSTANT, 150,30,0.8f,0.22f,0.03f,0,0},
        {"reversal", REVERSE, 300,30,0.85f,0.20f,0.03f,0,0},
        {"limited", LIMITED, 200,3,1.0f,0.18f,0,0,0},
        {"full_limit", FULL_LIMIT, 200,30,1.0f,0.18f,0,0.75f,0},
        {"transient", TRANSIENT, 200,30,1.0f,0.18f,0,0.25f,0.5f}
    };
    static const float gains[]={0,10,40,100};
    if (score_readout) {
        check_readout();
        puts("scenario,sign,ki,tail_native_mae_deg,tail_samples_10hz,tail_clean_mae_deg,tail_noise_mae_deg,tail_neg_bias_noise_mae_deg,tail_pos_bias_noise_mae_deg,peak_native_deg,peak_clean_10hz_deg");
    } else {
        puts("scenario,sign,ki,rms_deg,early_mae_deg,tail_mae_deg,final_deg,peak_deg,peak_rate_rad_s,saturated_s,cfd_limit_s,slew_s,mean_fin_travel_deg,peak_integral_rad_s");
    }
    for (unsigned s=0;s<sizeof scenarios/sizeof scenarios[0];s++) {
        Result baseline[2]={{0}};
        for (unsigned k=0;k<sizeof gains/sizeof gains[0];k++) {
            Result negative={0};
            for (int sign=-1;sign<=1;sign+=2) {
                Readout readout={0};
                Result r=run(&scenarios[s],gains[k],sign,score_readout ? &readout : NULL);
                if (score_readout) {
                    CHECK(readout.late_samples==10u);
                    double n=(double)readout.late_samples;
                    printf("%s,%+d,%.0f,%.4f,%u,%.6f,%.6f,%.6f,%.6f,%.4f,%.6f\n",
                        scenarios[s].name,sign,(double)gains[k],(double)r.tail_mae_deg,
                        readout.late_samples,readout.late_clean/n,readout.late_noise/n,
                        readout.late_negative_bias_noise/n,readout.late_positive_bias_noise/n,
                        (double)r.peak_deg,readout.peak_deg);
                } else {
                    printf("%s,%+d,%.0f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.5f\n",
                        scenarios[s].name,sign,(double)gains[k],(double)r.rms_deg,
                        (double)r.early_mae_deg,(double)r.tail_mae_deg,(double)r.final_deg,(double)r.peak_deg,
                        (double)r.peak_rate,(double)r.saturation_s,(double)r.authority_s,
                        (double)r.slew_s,(double)r.fin_travel_deg,(double)r.peak_integral);
                }
                unsigned side=sign>0 ? 1u : 0u;
                if (!k) baseline[side]=r;
                /* At 0.5 N m, the ideal PD equilibrium is about 1.1 degrees;
                 * allow for integer PWM and the nonlinear inverse. */
                if (s==0 && !k) CHECK(r.tail_mae_deg>0.9f && r.tail_mae_deg<1.3f);
                if (s==0 && gains[k]==100.0f) CHECK(r.tail_mae_deg<0.75f*baseline[side].tail_mae_deg);
                if (scenarios[s].disturbance==LIMITED) CHECK(r.saturation_s>0.1f);
                if (scenarios[s].disturbance==FULL_LIMIT) CHECK(r.authority_s>0.01f && r.slew_s>0.01f);
                if (sign<0) negative=r;
                else {
                    CHECK(fabsf(r.rms_deg-negative.rms_deg)<0.05f);
                    CHECK(fabsf(r.final_deg+negative.final_deg)<0.05f);
                    CHECK(fabsf(r.saturation_s-negative.saturation_s)<0.05f);
                }
            }
        }
    }
    return 0;
}
