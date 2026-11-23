#include "roll.h"
#include <math.h>
#include <string.h>

static float clamp(float x, float lo, float hi) { return fminf(hi,fmaxf(lo,x)); }
static bool positive(float x) { return isfinite(x) && x>0.0f; }
static bool unit(const float in[4], float out[4]) {
    float n=0.0f;
    for (unsigned i=0;i<4;i++) { if (!isfinite(in[i])) return false; n+=in[i]*in[i]; }
    if (!isfinite(n) || n<1.0e-12f) return false;
    n=1.0f/sqrtf(n);
    for (unsigned i=0;i<4;i++) out[i]=in[i]*n;
    return true;
}
void roll_default_config(RollConfig *c) {
    *c=(RollConfig){.natural_frequency=12.0f,.damping_ratio=0.8f,.integral_limit=1.0f,
        .inertia_wet=0.18f,.inertia_dry=0.18f,.fin_limit_rad=30.0f*ROLL_DEG,
        .slew_rad_s=6.98f,.single_fin=true};
    for (unsigned i=0;i<ROLL_CHANNELS;i++)
        c->channel[i]=(RollChannel){.linkage=1.0f,.travel_rad=ROLL_SERVO_LIMIT};
}
bool roll_config_valid(const RollConfig *c) {
    if (!c || !positive(c->natural_frequency) || !positive(c->damping_ratio) ||
        !positive(c->inertia_wet) || !positive(c->inertia_dry) ||
        c->inertia_dry>c->inertia_wet || !isfinite(c->burn_s) || c->burn_s<0.0f ||
        (c->burn_s==0.0f && c->inertia_dry!=c->inertia_wet) ||
        !positive(c->fin_limit_rad) || c->fin_limit_rad>ROLL_PI*0.5f ||
        !positive(c->slew_rad_s) || c->slew_rad_s>7.85f ||
        !isfinite(c->ki) || c->ki<0.0f || !positive(c->integral_limit) || !c->inverse) return false;
    float kp=c->natural_frequency*c->natural_frequency;
    float kd=2.0f*c->damping_ratio*c->natural_frequency;
    float ki_max=0.1f*kp*c->natural_frequency;
    if (!isfinite(kp) || !isfinite(kd) || !isfinite(ki_max) || c->ki>ki_max) return false;
    for (unsigned i=0;i<ROLL_CHANNELS;i++) {
        const RollChannel *s=&c->channel[i];
        if ((s->direction!=1 && s->direction!=-1) || !positive(s->linkage) ||
            !positive(s->travel_rad) || s->travel_rad>ROLL_SERVO_LIMIT ||
            !isfinite(s->trim_rad) || fabsf(s->trim_rad)>s->travel_rad ||
            !isfinite(s->linkage*c->fin_limit_rad)) return false;
    }
    return true;
}
void roll_neutral(RollController *c, uint32_t reason) {
    c->integral=0.0f;
    c->output.active=false; c->output.saturated=false; c->output.inhibit=reason;
    c->output.fin_rad=0.0f;
    for (unsigned i=0;i<ROLL_CHANNELS;i++) {
        c->output.raw[i]=c->output.clamped[i]=c->output.servo[i]=0.0f;
        c->output.pwm_us[i]=ROLL_NEUTRAL_US;
    }
}
void roll_init(RollController *c, const RollConfig *config) {
    RollConfig copy=*config;
    memset(c,0,sizeof *c); c->config=copy;
    roll_neutral(c,ROLL_INHIBIT_REFERENCE|ROLL_INHIBIT_ENVELOPE);
}
bool roll_set_reference(RollController *c, const float q[4]) {
    float normalized[4];
    if (!c || !q || !unit(q,normalized)) return false;
    memcpy(c->reference,normalized,sizeof normalized); c->have_reference=true;
    return true;
}
bool roll_error(const float q[4], const float ref[4], float *error) {
    float a[4], b[4], e[4];
    if (!q || !ref || !error || !unit(q,a) || !unit(ref,b)) return false;
    for (unsigned i=1;i<4;i++) a[i]=-a[i];
    eskf_multiply(a,b,e);
    /* Twist is undefined for a 180deg swing perpendicular to X. */
    if (e[0]*e[0]+e[1]*e[1]<1.0e-12f) return false;
    float angle=2.0f*atan2f(e[1],e[0]);
    if (angle>ROLL_PI) angle-=2.0f*ROLL_PI;
    if (angle<=-ROLL_PI) angle+=2.0f*ROLL_PI;
    *error=angle; return true;
}
float roll_euler(const float q[4]) {
    return atan2f(2.0f*(q[0]*q[1]+q[2]*q[3]),1.0f-2.0f*(q[1]*q[1]+q[2]*q[2]));
}
void roll_step(RollController *c, const RollInput *u) {
    if (!c || !u) return;
    RollOutput *o=&c->output; const RollConfig *cfg=&c->config;
    uint32_t elapsed=u->time_us-c->previous_us;
    bool timing=c->have_time && elapsed>=500u && elapsed<=1500u;
    c->previous_us=u->time_us; c->have_time=true;
    float dt=timing ? (float)elapsed*1.0e-6f : 0.0f;
    o->inhibit=0; o->saturated=false; o->model_result=ROLL_MODEL_NOT_READY;
    o->error_rad=o->rate_rad_s=o->roll_rad=o->acceleration_rad_s2=o->moment_nm=0.0f;
    o->altitude_input_m=o->speed_input_m_s=0.0f;
    bool valid=u->valid && isfinite(u->gyro_x_rad_s) && isfinite(u->axial_specific_force);
    for (unsigned i=0;i<3;i++)
        valid=valid && isfinite(u->state.p[i]) && isfinite(u->state.v[i]) && isfinite(u->state.bg[i]);
    float normalized[4]; valid=valid && unit(u->state.q,normalized);
    if (!valid) o->inhibit|=ROLL_INHIBIT_ESTIMATE;
    if (!timing) o->inhibit|=ROLL_INHIBIT_TIME;
    if (!roll_config_valid(cfg)) o->inhibit|=ROLL_INHIBIT_CONFIG;
    if (!c->have_reference) o->inhibit|=ROLL_INHIBIT_REFERENCE;
    if (u->use_flight_phase) {
        if (o->phase==ROLL_PAD && u->flight_phase==ROLL_BOOST) c->elapsed_launch_s=0.0f;
        else if (u->flight_phase==ROLL_BOOST || u->flight_phase==ROLL_COAST) c->elapsed_launch_s+=dt;
        o->phase=u->flight_phase;
    }
    if (u->terminate) o->phase=ROLL_APOGEE_DESCENT;
    if (u->pad_armed && o->phase==ROLL_PAD) c->armed=true;
    if (!u->use_flight_phase && valid && timing) {
        if (o->phase==ROLL_PAD && c->armed) {
            if (u->axial_specific_force>2.5f*ESKF_GRAVITY) {
                if (!c->launch_pending) { c->launch_pending=true; c->launch_since_us=u->time_us; }
                if (u->time_us-c->launch_since_us>=20000u) {
                    o->phase=ROLL_BOOST; c->elapsed_launch_s=0.0f; c->launch_pending=false;
                }
            } else c->launch_pending=false;
        } else if (o->phase==ROLL_BOOST || o->phase==ROLL_COAST) {
            c->elapsed_launch_s+=dt;
            if (u->burnout || (cfg->burn_s>0.0f && c->elapsed_launch_s>=cfg->burn_s)) o->phase=ROLL_COAST;
        }
        if (o->phase==ROLL_BOOST || o->phase==ROLL_COAST) {
            if (u->state.v[2]<-5.0f) c->seen_ascent=true;
            else if (c->seen_ascent) o->phase=ROLL_APOGEE_DESCENT;
        }
    } else c->launch_pending=false;
    float fraction=cfg->burn_s>0.0f ? clamp(c->elapsed_launch_s/cfg->burn_s,0.0f,1.0f) : 0.0f;
    o->inertia=cfg->inertia_wet-(cfg->inertia_wet-cfg->inertia_dry)*fraction;
    float speed=valid ? hypotf(hypotf(u->state.v[0],u->state.v[1]),u->state.v[2]) : 0.0f;
    /* Conditioning is diagnostic/numerical convenience, never permission to
     * evaluate the model at a different physical operating point. */
    o->altitude_input_m=valid ? clamp(-u->state.p[2],0.0f,2200.0f) : 0.0f;
    o->speed_input_m_s=valid ? clamp(speed,20.0f,320.0f) : 0.0f;
    if (!isfinite(speed) || o->phase!=ROLL_COAST ||
        speed<20.0f || speed>320.0f || u->state.p[2]>0.0f || u->state.p[2]<-2200.0f ||
        u->state.v[2]>=-5.0f) o->inhibit|=ROLL_INHIBIT_ENVELOPE;
    if (o->inhibit) { roll_neutral(c,o->inhibit); return; }
    if (!roll_error(normalized,c->reference,&o->error_rad)) {
        roll_neutral(c,ROLL_INHIBIT_ATTITUDE); return;
    }
    o->roll_rad=roll_euler(normalized);
    o->rate_rad_s=u->gyro_x_rad_s-u->state.bg[0];
    float wn=cfg->natural_frequency;
    o->acceleration_rad_s2=wn*wn*o->error_rad-2.0f*cfg->damping_ratio*wn*o->rate_rad_s+cfg->ki*c->integral;
    o->moment_nm=o->inertia*o->acceleration_rad_s2;
    if (cfg->damping) o->moment_nm-=cfg->damping(cfg->model,o->altitude_input_m,o->speed_input_m_s,o->rate_rad_s);
    if (!isfinite(o->moment_nm)) { roll_neutral(c,ROLL_INHIBIT_MODEL); return; }
    o->model_result=cfg->inverse(cfg->model,cfg->single_fin ? 0.25f*o->moment_nm : o->moment_nm,
                                  o->altitude_input_m,o->speed_input_m_s,&o->fin_rad);
    if ((o->model_result!=ROLL_MODEL_OK && o->model_result!=ROLL_MODEL_LIMITED) || !isfinite(o->fin_rad)) {
        roll_neutral(c,ROLL_INHIBIT_MODEL); return;
    }
    o->saturated=o->model_result==ROLL_MODEL_LIMITED;
    float fin=clamp(o->fin_rad,-cfg->fin_limit_rad,cfg->fin_limit_rad);
    o->saturated=o->saturated || fin!=o->fin_rad;
    for (unsigned i=0;i<ROLL_CHANNELS;i++) {
        const RollChannel *s=&cfg->channel[i];
        o->raw[i]=(float)s->direction*s->linkage*o->fin_rad+s->trim_rad;
        float demand=(float)s->direction*s->linkage*fin+s->trim_rad;
        /* Clamp fin travel about trim, then absolute horn travel and PWM limits.
         * 1520us +/-500us is asymmetric relative to the specified 1000..2000us. */
        float lo=fmaxf(-s->travel_rad,(1000.0f-1520.0f)*(ROLL_SERVO_LIMIT/500.0f));
        float hi=fminf(s->travel_rad,(2000.0f-1520.0f)*(ROLL_SERVO_LIMIT/500.0f));
        o->clamped[i]=clamp(demand,lo,hi);
        if (!isfinite(o->raw[i]) || !isfinite(demand)) { roll_neutral(c,ROLL_INHIBIT_CONFIG); return; }
        o->saturated=o->saturated || o->clamped[i]!=o->raw[i];
        o->servo[i]+=clamp(o->clamped[i]-o->servo[i],-cfg->slew_rad_s*dt,cfg->slew_rad_s*dt);
        float pulse=clamp(1520.0f+(500.0f/ROLL_SERVO_LIMIT)*o->servo[i],1000.0f,2000.0f);
        o->pwm_us[i]=(uint16_t)(pulse+0.5f);
    }
    /* Command uses I from the previous tick; saturation of that command decides
     * whether this tick's error is accumulated for the next tick. */
    if (!o->saturated) c->integral=clamp(c->integral+o->error_rad*dt,-cfg->integral_limit,cfg->integral_limit);
    o->active=true;
}
