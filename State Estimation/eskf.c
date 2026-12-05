#include "eskf.h"
#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_MANT_DIG == 24, "IEEE binary32 required");
_Static_assert(sizeof(EskfState) == 16 * sizeof(float), "nominal state layout");

static bool finite_vector(const float *v, unsigned n) {
    for (unsigned i = 0; i < n; i++) if (!isfinite(v[i])) return false;
    return true;
}
static float norm(const float v[3]) { return hypotf(hypotf(v[0], v[1]), v[2]); }
static bool normalize(float q[4]) {
    float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (!isfinite(n) || n < 1.0e-12f) return false;
    for (unsigned i = 0; i < 4; i++) q[i] /= n;
    return true;
}
void eskf_multiply(const float a[4], const float b[4], float out[4]) {
    float q[4] = {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
                  a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
                  a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
                  a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};
    memcpy(out, q, sizeof q);
}
void eskf_exp(const float v[3], float q[4]) {
    float angle = norm(v), scale;
    if (angle < 1.0e-5f) {
        q[0] = 1.0f - angle*angle/8.0f;
        scale = 0.5f - angle*angle/48.0f;
    } else {
        q[0] = cosf(0.5f * angle);
        scale = sinf(0.5f * angle) / angle;
    }
    for (unsigned i = 0; i < 3; i++) q[i+1] = scale * v[i];
}
void eskf_rotation(const float q[4], float r[3][3]) {
    float w=q[0], x=q[1], y=q[2], z=q[3];
    r[0][0]=1.0f-2.0f*(y*y+z*z); r[0][1]=2.0f*(x*y-w*z); r[0][2]=2.0f*(x*z+w*y);
    r[1][0]=2.0f*(x*y+w*z); r[1][1]=1.0f-2.0f*(x*x+z*z); r[1][2]=2.0f*(y*z-w*x);
    r[2][0]=2.0f*(x*z-w*y); r[2][1]=2.0f*(y*z+w*x); r[2][2]=1.0f-2.0f*(x*x+y*y);
}
static void skew(const float v[3], float s[3][3]) {
    s[0][0]=0.0f; s[0][1]=-v[2]; s[0][2]=v[1];
    s[1][0]=v[2]; s[1][1]=0.0f; s[1][2]=-v[0];
    s[2][0]=-v[1]; s[2][1]=v[0]; s[2][2]=0.0f;
}
static void identity(float a[ESKF_N][ESKF_N]) {
    memset(a, 0, sizeof(float)*ESKF_N*ESKF_N);
    for (unsigned i=0; i<ESKF_N; i++) a[i][i]=1.0f;
}
/* Exploit the sparsity of F and G without changing the specified equations. */
static void project(const float a[ESKF_N][ESKF_N], const float p[ESKF_N][ESKF_N],
                    float tmp[ESKF_N][ESKF_N], float out[ESKF_N][ESKF_N]) {
    memset(tmp, 0, sizeof(float)*ESKF_N*ESKF_N);
    for (unsigned i=0; i<ESKF_N; i++) for (unsigned k=0; k<ESKF_N; k++) {
        if (a[i][k] == 0.0f) continue;
        for (unsigned j=0; j<ESKF_N; j++) tmp[i][j] += a[i][k]*p[k][j];
    }
    for (unsigned i=0; i<ESKF_N; i++) for (unsigned j=0; j<=i; j++) {
        float sum=0.0f;
        for (unsigned k=0; k<ESKF_N; k++) sum += tmp[i][k]*a[j][k];
        out[i][j]=out[j][i]=sum;
    }
}
/* Smallest pivot kept, and the most negative pivot repaired, as shares of that state's variance. */
#ifndef ESKF_PIVOT_FLOOR
#define ESKF_PIVOT_FLOOR 1.0e-4f
#endif
#ifndef ESKF_PIVOT_REPAIR
#define ESKF_PIVOT_REPAIR 0.05f
#endif
uint32_t eskf_pivot_repairs; /* Count since power-on, for telemetry and tests. */
static bool covariance_ok(float p[ESKF_N][ESKF_N], float l[ESKF_N][ESKF_N]) {
    for (unsigned i=0; i<ESKF_N; i++) {
        if (!(p[i][i] > 0.0f) || !isfinite(p[i][i])) return false;
        for (unsigned j=0; j<i; j++) {
            float v=0.5f*p[i][j]+0.5f*p[j][i];
            if (!isfinite(v)) return false;
            p[i][j]=p[j][i]=v;
        }
    }
    /* A positive diagonal alone does not prove SPD in binary32. Reject a bad
     * candidate transaction instead of publishing an indefinite covariance. */
    for (unsigned i=0; i<ESKF_N; i++) for (unsigned j=0; j<=i; j++) {
        float sum=p[i][j];
        for (unsigned k=0; k<j; k++) sum-=l[i][k]*l[j][k];
        if (!isfinite(sum)) return false;
        if (i==j) {
            /* Without GNSS the horizontal position and velocity variances grow to 1e2..1e5 while
             * the bias variances stay near 1e-7. That range is beyond binary32, so a state that
             * is strongly correlated with the others can show a pivot a little below zero from
             * rounding alone (seen at -2e-4 on a 0.03 variance, with the estimate still within
             * a metre of truth). Such a pivot is raised to a small share of its own variance,
             * which only adds uncertainty. A pivot further below zero is still a fault. */
            float floor=ESKF_PIVOT_FLOOR*p[i][i];
            if (sum<floor) {
                if (sum< -ESKF_PIVOT_REPAIR*p[i][i]) return false;
                p[i][i]+=floor-sum; sum=floor;
                eskf_pivot_repairs++;
            }
            l[i][j]=sqrtf(sum);
        } else l[i][j]=sum/l[j][j];
    }
    return true;
}
static bool state_ok(const EskfState *x) {
    return finite_vector(x->p,3) && finite_vector(x->v,3) && finite_vector(x->q,4) &&
           finite_vector(x->bg,3) && finite_vector(x->ba,3);
}
void eskf_default_config(EskfConfig *c) {
    *c=(EskfConfig){.accel_var_lsm=0.0064f, .accel_var_adxl=9.0f, .gyro_var=0.000016f,
        .gyro_bias_var=1.0e-8f, .accel_bias_var=1.0e-6f,
        .baro_var=4.0f, .baro_transonic_gain=25.0f, .mag_var=1.0f,
        .mag_norm_tolerance=10.0f, .gate_baro=6.634897f, .gate_mag=11.344867f,
        .gate_gnss=16.811894f, .alignment_accel_tolerance=0.8f,
        .alignment_gyro_limit=0.15f, .alignment_accel_std=0.15f,
        .alignment_gyro_std=0.01f, .max_dt=0.02f};
    const float initial[5]={4.0f,1.0f,0.030461742f,0.0001f,0.04f};
    for (unsigned i=0; i<ESKF_N; i++) c->initial_variance[i]=initial[i/3];
    for (unsigned i=0; i<3; i++) c->mag_softiron[i][i]=1.0f;
}
bool eskf_init(Eskf *f, const EskfConfig *c) {
    if (!f || !c) return false;
    const float positive[]={c->accel_var_lsm,c->accel_var_adxl,c->gyro_var,c->baro_var,
        c->mag_var,c->mag_norm_tolerance,c->gate_baro,c->gate_mag,c->gate_gnss,
        c->alignment_accel_tolerance,c->alignment_gyro_limit,c->alignment_accel_std,
        c->alignment_gyro_std,c->max_dt};
    for (unsigned i=0; i<sizeof positive/sizeof *positive; i++)
        if (!isfinite(positive[i]) || positive[i]<=0.0f) return false;
    if (!isfinite(c->gyro_bias_var) || c->gyro_bias_var<0.0f ||
        !isfinite(c->accel_bias_var) || c->accel_bias_var<0.0f ||
        !isfinite(c->baro_transonic_gain) || c->baro_transonic_gain<0.0f ||
        !isfinite(c->declination_rad) || !finite_vector(c->mag_offset,3)) return false;
    for (unsigned i=0; i<3; i++) if (!finite_vector(c->mag_softiron[i],3)) return false;
    for (unsigned i=0; i<ESKF_N; i++)
        if (!isfinite(c->initial_variance[i]) || c->initial_variance[i]<=0.0f) return false;
    EskfConfig copy=*c;
    memset(f,0,sizeof *f);
    f->config=copy;
    f->x.q[0]=1.0f;
    for (unsigned i=0; i<ESKF_N; i++) f->p[i][i]=copy.initial_variance[i];
    return true;
}
void eskf_calibrate_mag(const EskfConfig *c, const float raw[3], float out[3]) {
    float d[3], result[3]={0};
    for (unsigned i=0; i<3; i++) d[i]=raw[i]-c->mag_offset[i];
    for (unsigned i=0; i<3; i++) for (unsigned j=0; j<3; j++)
        result[i]+=c->mag_softiron[i][j]*d[j];
    memcpy(out,result,sizeof result);
}
EskfResult eskf_align(Eskf *f, EskfAlignment *a, const EskfImu *imu,
                      const float raw_mag[3], float pressure, float temperature) {
    if (!f || !a || !imu) return ESKF_INVALID;
    if (f->aligned) return ESKF_OK;
    if (!finite_vector(imu->gyro,3) || !finite_vector(imu->lsm,3) ||
        fabsf(norm(imu->lsm)-ESKF_GRAVITY)>f->config.alignment_accel_tolerance ||
        norm(imu->gyro)>f->config.alignment_gyro_limit) {
        memset(a,0,sizeof *a);
        return ESKF_REJECTED;
    }
    if (a->count<ESKF_ALIGN_SAMPLES) {
        a->count++;
        for (unsigned i=0; i<3; i++) {
            float dg=imu->gyro[i]-a->gyro[i], da=imu->lsm[i]-a->accel[i];
            a->gyro[i]+=dg/(float)a->count; a->accel[i]+=da/(float)a->count;
            a->gyro_m2[i]+=dg*(imu->gyro[i]-a->gyro[i]);
            a->accel_m2[i]+=da*(imu->lsm[i]-a->accel[i]);
        }
    }
    if (a->count<ESKF_ALIGN_SAMPLES) return ESKF_NOT_READY;
    for (unsigned i=0; i<3; i++) {
        if (a->gyro_m2[i]>(float)(a->count-1)*f->config.alignment_gyro_std*f->config.alignment_gyro_std ||
            a->accel_m2[i]>(float)(a->count-1)*f->config.alignment_accel_std*f->config.alignment_accel_std) {
            memset(a,0,sizeof *a);
            return ESKF_REJECTED;
        }
    }
    if (!raw_mag || !finite_vector(raw_mag,3) || !isfinite(pressure) ||
        pressure<10000.0f || pressure>120000.0f || !isfinite(temperature) ||
        temperature<180.0f || temperature>350.0f) {
        memset(a,0,sizeof *a);
        return ESKF_NOT_READY;
    }
    float m[3]; eskf_calibrate_mag(&f->config,raw_mag,m);
    float mn=norm(m);
    if (!isfinite(mn) || mn<1.0f) {
        memset(a,0,sizeof *a);
        return ESKF_INVALID;
    }
    float roll=atan2f(-a->accel[1],-a->accel[2]);
    float pitch=atan2f(a->accel[0],hypotf(a->accel[1],a->accel[2]));
    float sr=sinf(roll), cr=cosf(roll), sp=sinf(pitch), cp=cosf(pitch);
    float mx=cp*m[0]+sp*sr*m[1]+sp*cr*m[2], my=cr*m[1]-sr*m[2];
    if (hypotf(mx,my)<0.01f*mn) {
        memset(a,0,sizeof *a);
        return ESKF_INVALID; /* heading unobservable */
    }
    float yaw=atan2f(-my,mx)+f->config.declination_rad;
    float qx[4]={cosf(roll*0.5f),sinf(roll*0.5f),0,0};
    float qy[4]={cosf(pitch*0.5f),0,sinf(pitch*0.5f),0};
    float qz[4]={cosf(yaw*0.5f),0,0,sinf(yaw*0.5f)};
    f->x=(EskfState){0};
    eskf_multiply(qz,qy,f->x.q); eskf_multiply(f->x.q,qx,f->x.q);
    if (!normalize(f->x.q)) return ESKF_NUMERIC;
    memcpy(f->x.bg,a->gyro,sizeof f->x.bg);
    float r[3][3]; eskf_rotation(f->x.q,r);
    for (unsigned i=0; i<3; i++) {
        f->mag_ref_n[i]=0.0f;
        for (unsigned j=0; j<3; j++) f->mag_ref_n[i]+=r[i][j]*m[j];
    }
    f->pressure_ref_pa=pressure; f->temperature_ref_k=temperature; f->mag_ref_norm=mn;
    f->aligned=true;
    return ESKF_OK;
}
EskfResult eskf_predict(Eskf *f, const EskfImu *u) {
    if (!f || !u) return ESKF_INVALID;
    if (!f->aligned) return ESKF_NOT_READY;
    if (!finite_vector(u->gyro,3) || !finite_vector(u->lsm,3) ||
        !isfinite(u->dt) || u->dt<=0.0f || u->dt>f->config.max_dt) return ESKF_INVALID;
    float magnitude=norm(u->lsm);
    bool high=f->high_g ? magnitude>=13.5f*ESKF_GRAVITY : magnitude>14.5f*ESKF_GRAVITY;
    if (high && (!u->adxl_valid || !finite_vector(u->adxl,3))) return ESKF_INVALID;
    float a[3], wdt[3], r[3][3], s[3][3], dq[4], dr[3][3], an[3]={0,0,ESKF_GRAVITY};
    for (unsigned i=0; i<3; i++) {
        a[i]=(high ? u->adxl[i] : u->lsm[i])-f->x.ba[i];
        wdt[i]=(u->gyro[i]-f->x.bg[i])*u->dt;
    }
    eskf_rotation(f->x.q,r); skew(a,s); eskf_exp(wdt,dq); eskf_rotation(dq,dr);
    EskfState next=f->x;
    for (unsigned i=0; i<3; i++) {
        for (unsigned j=0; j<3; j++) an[i]+=r[i][j]*a[j];
        next.p[i]+=f->x.v[i]*u->dt+0.5f*an[i]*u->dt*u->dt;
        next.v[i]+=an[i]*u->dt;
    }
    eskf_multiply(f->x.q,dq,next.q);
    if (!normalize(next.q) || !state_ok(&next)) return ESKF_NUMERIC;
    float (*fx)[ESKF_N]=f->work.a;
    identity(fx);
    for (unsigned i=0; i<3; i++) {
        fx[i][i+3]=u->dt; fx[i+6][i+9]=-u->dt;
        for (unsigned j=0; j<3; j++) {
            fx[i+3][j+6]=0.0f;
            for (unsigned k=0; k<3; k++) fx[i+3][j+6]-=r[i][k]*s[k][j]*u->dt;
            fx[i+3][j+12]=-r[i][j]*u->dt;
            fx[i+6][j+6]=dr[j][i];
        }
    }
    project(fx,f->p,f->work.b,f->work.c);
    float av=high ? f->config.accel_var_adxl : f->config.accel_var_lsm;
    for (unsigned i=0; i<3; i++) {
        f->work.c[i+3][i+3]+=av*u->dt*u->dt;
        f->work.c[i+6][i+6]+=f->config.gyro_var*u->dt*u->dt;
        f->work.c[i+9][i+9]+=f->config.gyro_bias_var*u->dt;
        f->work.c[i+12][i+12]+=f->config.accel_bias_var*u->dt;
    }
    if (!covariance_ok(f->work.c,f->work.a)) return ESKF_NUMERIC;
    /* Both endpoints guard against entering/leaving the quarantine in one tick. */
    baro_guard_step(&f->baro_guard,fmaxf(norm(f->x.v),norm(next.v)),u->dt);
    f->x=next; f->high_g=high;
    memcpy(f->p,f->work.c,sizeof f->p);
    return ESKF_OK;
}
/* Cholesky solves avoid explicitly forming S^-1. */
static bool cholesky(float s[ESKF_M][ESKF_M], unsigned n) {
    for (unsigned i=0; i<n; i++) for (unsigned j=0; j<=i; j++) {
        float sum=s[i][j];
        for (unsigned k=0; k<j; k++) sum-=s[i][k]*s[j][k];
        if (!isfinite(sum) || (i==j && sum<=0.0f)) return false;
        s[i][j]=i==j ? sqrtf(sum) : sum/s[j][j];
    }
    return true;
}
static void solve(const float l[ESKF_M][ESKF_M], unsigned n, const float *b, float *x) {
    for (unsigned i=0; i<n; i++) {
        float v=b[i];
        for (unsigned j=0; j<i; j++) v-=l[i][j]*x[j];
        x[i]=v/l[i][i];
    }
    for (int i=(int)n-1; i>=0; i--) {
        float v=x[i];
        for (unsigned j=(unsigned)i+1; j<n; j++) v-=l[j][i]*x[j];
        x[i]=v/l[i][i];
    }
}
static EskfResult update(Eskf *f, unsigned m, const float *y, const float *variance, float gate) {
    EskfWorkspace *w=&f->work;
    for (unsigned j=0; j<m; j++) {
        if (!isfinite(y[j]) || !isfinite(variance[j]) || variance[j]<=0.0f) return ESKF_INVALID;
        for (unsigned i=0; i<ESKF_N; i++) {
            w->ph[i][j]=0.0f;
            for (unsigned k=0; k<ESKF_N; k++) w->ph[i][j]+=f->p[i][k]*w->h[j][k];
        }
    }
    for (unsigned i=0; i<m; i++) for (unsigned j=0; j<m; j++) {
        float v=i==j ? variance[i] : 0.0f;
        for (unsigned k=0; k<ESKF_N; k++) v+=w->h[i][k]*w->ph[k][j];
        w->s[i][j]=v;
    }
    if (!cholesky(w->s,m)) return ESKF_NUMERIC;
    float solved[ESKF_M]={0}, dx[ESKF_N]={0};
    solve(w->s,m,y,solved);
    float nis=0.0f;
    for (unsigned i=0; i<m; i++) nis+=y[i]*solved[i];
    if (!isfinite(nis) || nis<0.0f) return ESKF_NUMERIC;
    f->last_nis=nis;
    if (nis>gate) return ESKF_REJECTED;
    for (unsigned i=0; i<ESKF_N; i++) {
        solve(w->s,m,w->ph[i],w->k[i]);
        for (unsigned j=0; j<m; j++) dx[i]+=w->k[i][j]*y[j];
    }
    identity(w->a);
    for (unsigned i=0; i<ESKF_N; i++) for (unsigned j=0; j<ESKF_N; j++)
        for (unsigned k=0; k<m; k++) w->a[i][j]-=w->k[i][k]*w->h[k][j];
    project(w->a,f->p,w->b,w->c);
    for (unsigned i=0; i<ESKF_N; i++) for (unsigned j=0; j<=i; j++) {
        float v=0.0f;
        for (unsigned k=0; k<m; k++) v+=w->k[i][k]*variance[k]*w->k[j][k];
        w->c[i][j]+=v; w->c[j][i]=w->c[i][j];
    }
    EskfState next=f->x;
    for (unsigned i=0; i<3; i++) {
        next.p[i]+=dx[i]; next.v[i]+=dx[i+3];
        next.bg[i]+=dx[i+9]; next.ba[i]+=dx[i+12];
    }
    float dq[4], s[3][3]; eskf_exp(&dx[6],dq); eskf_multiply(next.q,dq,next.q);
    if (!normalize(next.q) || !state_ok(&next)) return ESKF_NUMERIC;
    identity(w->a); skew(&dx[6],s);
    for (unsigned i=0; i<3; i++) for (unsigned j=0; j<3; j++) w->a[i+6][j+6]-=0.5f*s[i][j];
    /* G P G^T; work.c is input, work.b temporary, work.a is still G. */
    project(w->a,w->c,w->b,w->c);
    if (!covariance_ok(w->c,w->a)) return ESKF_NUMERIC;
    f->x=next;
    memcpy(f->p,w->c,sizeof f->p);
    return ESKF_OK;
}

EskfResult eskf_baro(Eskf *f, float pressure) {
    if (!f) return ESKF_INVALID;
    if (!f->aligned) return ESKF_NOT_READY;
    if (!isfinite(pressure) || pressure<10000.0f || pressure>120000.0f) return ESKF_INVALID;
    if (!baro_guard_step(&f->baro_guard,norm(f->x.v),0.0f)) return ESKF_REJECTED;
    float height=287.05f*f->temperature_ref_k/ESKF_GRAVITY*logf(f->pressure_ref_pa/pressure);
    float v=fmaxf(0.0f,(norm(f->x.v)-260.0f)/40.0f);
    float variance=f->config.baro_var*(1.0f+f->config.baro_transonic_gain*v*v);
    float y=-height-f->x.p[2];
    memset(f->work.h,0,sizeof f->work.h); f->work.h[0][2]=1.0f;
    return update(f,1,&y,&variance,f->config.gate_baro);
}
EskfResult eskf_mag(Eskf *f, const float raw[3]) {
    if (!f || !raw || !finite_vector(raw,3)) return ESKF_INVALID;
    if (!f->aligned) return ESKF_NOT_READY;
    float m[3]; eskf_calibrate_mag(&f->config,raw,m);
    if (!finite_vector(m,3)) return ESKF_INVALID;
    if (fabsf(norm(m)-f->mag_ref_norm)>f->config.mag_norm_tolerance) return ESKF_REJECTED;
    float r[3][3], predicted[3]={0}, y[3], s[3][3]; eskf_rotation(f->x.q,r);
    for (unsigned i=0; i<3; i++) {
        for (unsigned j=0; j<3; j++) predicted[i]+=r[j][i]*f->mag_ref_n[j];
        y[i]=m[i]-predicted[i];
    }
    skew(predicted,s); memset(f->work.h,0,sizeof f->work.h);
    for (unsigned i=0; i<3; i++) for (unsigned j=0; j<3; j++) f->work.h[i][j+6]=s[i][j];
    float variance[3]={f->config.mag_var,f->config.mag_var,f->config.mag_var};
    return update(f,3,y,variance,f->config.gate_mag);
}
EskfResult eskf_gnss(Eskf *f, const float position[3], const float velocity[3], const float variance[6]) {
    if (!f || !position || !velocity || !variance) return ESKF_INVALID;
    if (!f->aligned) return ESKF_NOT_READY;
    float y[6]; memset(f->work.h,0,sizeof f->work.h);
    for (unsigned i=0; i<3; i++) { y[i]=position[i]-f->x.p[i]; y[i+3]=velocity[i]-f->x.v[i]; }
    for (unsigned i=0; i<6; i++) f->work.h[i][i]=1.0f;
    float previous_speed=norm(f->x.v);
    EskfResult result=update(f,6,y,variance,f->config.gate_gnss);
    if (result==ESKF_OK)
        baro_guard_step(&f->baro_guard,fmaxf(previous_speed,norm(f->x.v)),0.0f);
    return result;
}
