#include "cfd.h"
#include <math.h>

/* Generated without rounding source decimals; the compiler rounds once to float.
 * [power of d][power of V][power of h]. Provenance: fin_load_equations.txt. */
#include "cfd_coefficients.inc"

void cfd_defaults(FinCfd *m) {
    *m=(FinCfd){0};
}
bool cfd_coefficients(CfdComponent component,float v, float h, float c[5]) {
    if ((unsigned)component>CFD_MZ || !c || !isfinite(v) || !isfinite(h)) return false;
    for (unsigned d=0;d<5;d++) {
        c[d]=0.0f;
        for (int j=5;j>=0;j--) c[d]=c[d]*v+(loads[component][d][j][0]+h*loads[component][d][j][1]);
        if (!isfinite(c[d])) return false;
    }
    return true;
}
bool cfd_my_coefficients(float v,float h,float c[5]) { return cfd_coefficients(CFD_MY,v,h,c); }
bool cfd_loads(float rad,float v,float h,float force[3],float moment[3]) {
    if (!force || !moment || !isfinite(rad)) return false;
    for (unsigned i=0;i<6;i++) {
        float c[5]; if (!cfd_coefficients((CfdComponent)i,v,h,c)) return false;
        float load=cfd_polynomial(c,rad/ROLL_DEG); if (!isfinite(load)) return false;
        if (i<3) force[i]=load; else moment[i-3]=load;
    }
    return true;
}
float cfd_polynomial(const float c[5], float d) {
    return (((c[4]*d+c[3])*d+c[2])*d+c[1])*d+c[0];
}
static float slope(const float c[5], float d) {
    return ((4.0f*c[4]*d+3.0f*c[3])*d+2.0f*c[2])*d+c[1];
}
static bool consistent(const float c[5], float d, float direction) {
    float s=slope(c,d)*direction;
    return isfinite(s) && s>1.0e-6f;
}
RollModelResult cfd_inverse_polynomial(const float c[5], float target, float lo, float hi, float *d) {
    if (!c || !d || !isfinite(target) || !isfinite(lo) || !isfinite(hi) || !(lo<hi)) return ROLL_MODEL_INVALID;
    for (unsigned i=0;i<5;i++) if (!isfinite(c[i])) return ROLL_MODEL_INVALID;
    float left=cfd_polynomial(c,lo), right=cfd_polynomial(c,hi);
    if (!isfinite(left) || !isfinite(right)) return ROLL_MODEL_INVALID;
    float direction=right>left ? 1.0f : -1.0f;
    if (!consistent(c,lo,direction) || !consistent(c,hi,direction)) return ROLL_MODEL_NONMONOTONIC;
    /* Derivative is cubic. Its extrema are roots of 12 c4 d^2+6 c3 d+2 c2. */
    float a=12.0f*c[4], b=6.0f*c[3], k=2.0f*c[2], roots[2];
    unsigned count=0;
    if (a==0.0f) {
        if (b!=0.0f) roots[count++]=-k/b;
    } else {
        /* Scale to avoid overflow in the discriminant for arbitrary fits. */
        float scale=fmaxf(fabsf(a),fmaxf(fabsf(b),fabsf(k)));
        a/=scale; b/=scale; k/=scale;
        float discriminant=b*b-4.0f*a*k;
        if (discriminant>=0.0f) {
            float q=-0.5f*(b+copysignf(sqrtf(discriminant),b));
            if (q==0.0f) roots[count++]=0.0f;
            else { roots[count++]=q/a; roots[count++]=k/q; }
        }
    }
    for (unsigned i=0;i<count;i++)
        if (roots[i]>lo && roots[i]<hi && !consistent(c,roots[i],direction)) return ROLL_MODEL_NONMONOTONIC;
    float t=target*direction, l=left*direction, r=right*direction;
    if (t<=l) { *d=lo; return t<l ? ROLL_MODEL_LIMITED : ROLL_MODEL_OK; }
    if (t>=r) { *d=hi; return t>r ? ROLL_MODEL_LIMITED : ROLL_MODEL_OK; }
    for (unsigned i=0;i<24;i++) {
        float mid=lo+0.5f*(hi-lo);
        if (cfd_polynomial(c,mid)*direction<t) lo=mid;
        else hi=mid;
    }
    *d=lo+0.5f*(hi-lo);
    return ROLL_MODEL_OK;
}
RollModelResult cfd_roll_inverse(void *context, float moment, float agl, float speed, float *fin) {
    const FinCfd *m=context;
    if (!m || !fin || !isfinite(moment) || !isfinite(agl) || !isfinite(speed)) return ROLL_MODEL_INVALID;
    if (!m->have_pad_msl) return ROLL_MODEL_NOT_READY;
    float h=m->pad_msl_m+agl;
    /* AGL clamping in the controller never makes MSL or airspeed extrapolation
     * valid. The supplied source supports only these environmental bounds. */
    return cfd_roll_inverse_msl(NULL,moment,h,speed,fin);
}
RollModelResult cfd_roll_inverse_msl(void *unused,float moment,float h,float speed,float *fin) {
    (void)unused;
    if (!fin || !isfinite(moment) || !isfinite(h) || !isfinite(speed)) return ROLL_MODEL_INVALID;
    if (h<100.0f || h>1400.0f || speed<50.0f || speed>320.0f) return ROLL_MODEL_DOMAIN;
    float c[5],degrees;
    if (!cfd_my_coefficients(speed,h,c)) return ROLL_MODEL_INVALID;
    c[0]=0.0f; /* Approved incremental mirrored response for ALL control paths. */
    float direction=cfd_polynomial(c,30.0f)<0.0f ? -1.0f : 1.0f;
    for (unsigned i=1;i<5;i++) c[i]*=direction;
    RollModelResult r=cfd_inverse_polynomial(c,fabsf(moment),0.0f,30.0f,&degrees);
    if (r==ROLL_MODEL_OK || r==ROLL_MODEL_LIMITED) *fin=copysignf(degrees*ROLL_DEG,moment);
    return r;
}
