#include "navigation.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"estimation line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static void near(float got, double expected, double tolerance) {
    if (!isfinite(got) || fabs((double)got-expected)>tolerance) {
        fprintf(stderr,"got %.9g expected %.12g tolerance %.3g\n",(double)got,expected,tolerance); exit(1);
    }
}
static Eskf f, backup;
static Navigation immediate, delayed;
static const float field[3]={23.0f,0.0f,41.0f};
static const EskfImu rest={.lsm={0.0f,0.0f,-ESKF_GRAVITY},.dt=0.001f};
static void init_filter(Eskf *filter) {
    EskfConfig c; eskf_default_config(&c); CHECK(eskf_init(filter,&c));
    EskfAlignment a={0};
    for (unsigned i=0; i<ESKF_ALIGN_SAMPLES; i++)
        CHECK(eskf_align(filter,&a,&rest,field,101325.0f,288.15f)==(i+1==ESKF_ALIGN_SAMPLES ? ESKF_OK : ESKF_NOT_READY));
}
static void positive_covariance(const Eskf *filter) {
    double l[15][15]={0};
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<=i; j++) {
        CHECK(isfinite(filter->p[i][j]));
        near(filter->p[i][j],filter->p[j][i],1e-7);
        double sum=filter->p[i][j];
        for (unsigned k=0; k<j; k++) sum-=l[i][k]*l[j][k];
        if (i==j) { CHECK(sum>0.0); l[i][j]=sqrt(sum); }
        else l[i][j]=sum/l[j][j];
    }
    double qn=0;
    for (unsigned i=0; i<4; i++) qn+=(double)filter->x.q[i]*filter->x.q[i];
    CHECK(fabs(qn-1.0)<3e-7);
}
static void same_estimate(const Eskf *a, const Eskf *b, float tolerance) {
    for (unsigned i=0; i<3; i++) {
        near(a->x.p[i],b->x.p[i],tolerance); near(a->x.v[i],b->x.v[i],tolerance);
        near(a->x.bg[i],b->x.bg[i],tolerance); near(a->x.ba[i],b->x.ba[i],tolerance);
    }
    for (unsigned i=0; i<4; i++) near(a->x.q[i],b->x.q[i],tolerance);
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) near(a->p[i][j],b->p[i][j],tolerance);
    CHECK(a->high_g==b->high_g);
}
static void alignment(void) {
    init_filter(&f);
    near(f.x.q[0],1.0,1e-6); near(f.mag_ref_norm,sqrt(23.0*23+41.0*41),1e-5);
    EskfConfig c; eskf_default_config(&c); c.declination_rad=0.2f;
    c.mag_offset[0]=2.0f; c.mag_softiron[1][1]=2.0f;
    CHECK(eskf_init(&f,&c));
    EskfAlignment a={0}; EskfImu u=rest;
    u.gyro[0]=0.01f; u.gyro[1]=-0.02f; u.gyro[2]=0.03f;
    /* Synthetic tilted attitude, independently construct body gravity and field. */
    float phi[3]={0.4f,-0.2f,0.3f}, q[4], r[3][3], body[3]={0};
    eskf_exp(phi,q); eskf_rotation(q,r);
    for (unsigned i=0; i<3; i++) {
        u.lsm[i]=-ESKF_GRAVITY*r[2][i];
        for (unsigned j=0; j<3; j++) body[i]+=r[j][i]*field[j];
    }
    body[0]+=2.0f; body[1]*=0.5f;
    for (unsigned i=0; i<2000; i++) eskf_align(&f,&a,&u,body,101325.0f,288.15f);
    CHECK(f.aligned);
    for (unsigned i=0; i<3; i++) near(f.x.bg[i],u.gyro[i],1e-7);
    eskf_rotation(f.x.q,r);
    for (unsigned i=0; i<3; i++) {
        float force=0; for (unsigned j=0; j<3; j++) force+=r[i][j]*u.lsm[j];
        near(force,i==2 ? -ESKF_GRAVITY : 0,3e-6);
    }
    near(atan2f(f.mag_ref_n[1],f.mag_ref_n[0]),0.2,1e-6);
    CHECK(eskf_init(&f,&c)); a=(EskfAlignment){0};
    for (unsigned i=0; i<1000; i++) eskf_align(&f,&a,&rest,field,101325,288.15f);
    u=rest; u.lsm[0]=20.0f;
    CHECK(eskf_align(&f,&a,&u,field,101325,288.15f)==ESKF_REJECTED && a.count==0);
    for (unsigned i=0; i<2000; i++) eskf_align(&f,&a,&rest,NULL,0,0);
    CHECK(!f.aligned && a.count==0);
    for (unsigned i=0; i<2000; i++) eskf_align(&f,&a,&rest,field,101325,288.15f);
    CHECK(f.aligned);
    /* Near-vertical launch rail does not require a nonsingular Euler yaw state. */
    CHECK(eskf_init(&f,&c)); a=(EskfAlignment){0}; u=rest;
    u.lsm[0]=ESKF_GRAVITY; u.lsm[2]=0;
    const float vertical_field[3]={-41,0,23};
    for (unsigned i=0; i<2000; i++) eskf_align(&f,&a,&u,vertical_field,101325,288.15f);
    CHECK(f.aligned); positive_covariance(&f);
}
static void prediction_reference(void) {
    init_filter(&f);
    const float rotation[3]={0.21f,-0.42f,0.13f}; eskf_exp(rotation,f.x.q);
    EskfImu u={.gyro={0.3f,-0.7f,1.1f},.lsm={5,-2,-8},.dt=1.0f/960.0f};
    for (unsigned i=0; i<3; i++) { f.x.ba[i]=0.1f*(float)(i+1); f.x.bg[i]=-0.01f*(float)(i+1); }
    /* Dense, independently computed double F P F' + Q oracle. */
    double a[15][15], p[15][15], tmp[15][15]={0}, expected[15][15]={0}, fx[15][15]={0};
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) a[i][j]=sin((double)(i*17+j*3+1))*0.03;
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) {
        double sum=i==j ? 0.2 : 0;
        for (unsigned k=0; k<15; k++) sum+=a[i][k]*a[j][k];
        f.p[i][j]=(float)sum; p[i][j]=f.p[i][j];
    }
    float r[3][3], dr[3][3], wdt[3], dq[4]; eskf_rotation(f.x.q,r);
    double accel[3];
    for (unsigned i=0; i<3; i++) { accel[i]=u.lsm[i]-f.x.ba[i]; wdt[i]=(u.gyro[i]-f.x.bg[i])*u.dt; }
    eskf_exp(wdt,dq); eskf_rotation(dq,dr);
    double s[3][3]={{0,-accel[2],accel[1]},{accel[2],0,-accel[0]},{-accel[1],accel[0],0}};
    for (unsigned i=0; i<15; i++) fx[i][i]=1;
    for (unsigned i=0; i<3; i++) {
        fx[i][i+3]=u.dt; fx[i+6][i+9]=-u.dt;
        for (unsigned j=0; j<3; j++) {
            for (unsigned k=0; k<3; k++) fx[i+3][j+6]-=(double)r[i][k]*s[k][j]*u.dt;
            fx[i+3][j+12]=-(double)r[i][j]*u.dt; fx[i+6][j+6]=dr[j][i];
        }
    }
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++)
        for (unsigned k=0; k<15; k++) tmp[i][j]+=fx[i][k]*p[k][j];
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++)
        for (unsigned k=0; k<15; k++) expected[i][j]+=tmp[i][k]*fx[j][k];
    for (unsigned i=0; i<3; i++) {
        expected[i+3][i+3]+=(double)f.config.accel_var_lsm*u.dt*u.dt;
        expected[i+6][i+6]+=(double)f.config.gyro_var*u.dt*u.dt;
        expected[i+9][i+9]+=(double)f.config.gyro_bias_var*u.dt;
        expected[i+12][i+12]+=(double)f.config.accel_bias_var*u.dt;
    }
    CHECK(eskf_predict(&f,&u)==ESKF_OK);
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) near(f.p[i][j],expected[i][j],1e-7);
    positive_covariance(&f);
    init_filter(&f); u=rest; u.lsm[0]=2.0f;
    for (unsigned i=0; i<1000; i++) CHECK(eskf_predict(&f,&u)==ESKF_OK);
    near(f.x.p[0],1.0,2e-5); near(f.x.v[0],2.0,3e-5); near(f.x.p[2],0,1e-7);
    init_filter(&f); u=rest; u.gyro[2]=1.0f;
    for (unsigned i=0; i<1000; i++) CHECK(eskf_predict(&f,&u)==ESKF_OK);
    near(f.x.q[0],cos(0.5),5e-6); near(f.x.q[3],sin(0.5),5e-6);
}
static void handoff(void) {
    init_filter(&f); EskfImu u=rest; u.lsm[0]=14.5f*ESKF_GRAVITY; u.lsm[2]=0;
    CHECK(eskf_predict(&f,&u)==ESKF_OK && !f.high_g);
    u.lsm[0]=14.6f*ESKF_GRAVITY; backup=f;
    CHECK(eskf_predict(&f,&u)==ESKF_INVALID); same_estimate(&f,&backup,0);
    u.adxl_valid=true; u.adxl[0]=20.0f*ESKF_GRAVITY;
    CHECK(eskf_predict(&f,&u)==ESKF_OK && f.high_g);
    near(f.x.v[0]-backup.x.v[0],20.0*ESKF_GRAVITY*0.001,1e-7);
    u.lsm[0]=14.0f*ESKF_GRAVITY;
    CHECK(eskf_predict(&f,&u)==ESKF_OK && f.high_g);
    u.lsm[0]=13.5f*ESKF_GRAVITY;
    CHECK(eskf_predict(&f,&u)==ESKF_OK && f.high_g);
    u.lsm[0]=13.4f*ESKF_GRAVITY;
    CHECK(eskf_predict(&f,&u)==ESKF_OK && !f.high_g);
    backup=f; u.gyro[0]=NAN;
    CHECK(eskf_predict(&f,&u)==ESKF_INVALID); same_estimate(&f,&backup,0);
}
static void update_reference(void) {
    init_filter(&f);
    /* Dense covariance couples a scalar barometer innovation into every state.
     * Check Joseph AND attitude-reset projection against a double oracle. */
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++)
        f.p[i][j]=(i==j ? 1.0f : 0.0f)+0.001f*(float)((i+1)*(j+1));
    backup=f;
    float pressure=101300.0f;
    float height=287.05f*f.temperature_ref_k/ESKF_GRAVITY*logf(f.pressure_ref_pa/pressure);
    double y=-height, s=f.p[2][2]+(double)f.config.baro_var, k[15], dx[15], a[15][15], jcov[15][15]={0};
    for (unsigned i=0; i<15; i++) { k[i]=f.p[i][2]/s; dx[i]=k[i]*y; }
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) a[i][j]=(i==j ? 1.0 : 0.0)-(j==2 ? k[i] : 0.0);
    double tmp[15][15]={0};
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) for (unsigned t=0; t<15; t++) tmp[i][j]+=a[i][t]*f.p[t][j];
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) {
        for (unsigned t=0; t<15; t++) jcov[i][j]+=tmp[i][t]*a[j][t];
        jcov[i][j]+=k[i]*f.config.baro_var*k[j];
    }
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) a[i][j]=i==j ? 1.0 : 0.0;
    a[6][7]=0.5*dx[8]; a[6][8]=-0.5*dx[7]; a[7][6]=-0.5*dx[8];
    a[7][8]=0.5*dx[6]; a[8][6]=0.5*dx[7]; a[8][7]=-0.5*dx[6];
    memset(tmp,0,sizeof tmp);
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) for (unsigned t=0; t<15; t++) tmp[i][j]+=a[i][t]*jcov[t][j];
    CHECK(eskf_baro(&f,pressure)==ESKF_OK);
    near(f.last_nis,y*y/s,1e-6);
    for (unsigned i=0; i<15; i++) for (unsigned j=0; j<15; j++) {
        double expected=0; for (unsigned t=0; t<15; t++) expected+=tmp[i][t]*a[j][t];
        near(f.p[i][j],expected,4e-7);
    }
    for (unsigned i=0; i<3; i++) {
        near(f.x.p[i],dx[i],1e-7); near(f.x.v[i],dx[i+3],1e-7);
        near(f.x.bg[i],dx[i+9],1e-7); near(f.x.ba[i],dx[i+12],1e-7);
    }
    double angle=sqrt(dx[6]*dx[6]+dx[7]*dx[7]+dx[8]*dx[8]);
    near(f.x.q[0],cos(angle/2),1e-7);
    for (unsigned i=0; i<3; i++) near(f.x.q[i+1],dx[i+6]/angle*sin(angle/2),1e-7);
    positive_covariance(&f);
    init_filter(&f); backup=f;
    CHECK(eskf_baro(&f,50000)==ESKF_REJECTED); same_estimate(&f,&backup,0);
    CHECK(eskf_baro(&f,NAN)==ESKF_INVALID); same_estimate(&f,&backup,0);
    CHECK(eskf_baro(&f,101300)==ESKF_OK);
    f=backup; f.x.v[0]=300;
    backup=f;
    CHECK(eskf_baro(&f,101300)==ESKF_REJECTED && f.baro_guard.blocked);
    same_estimate(&f,&backup,0);
    init_filter(&f);
    const float p[3]={1,2,3}, v[3]={0.1f,0.2f,0.3f}, var[6]={4,4,4,1,1,1};
    CHECK(eskf_gnss(&f,p,v,var)==ESKF_OK);
    for (unsigned i=0; i<3; i++) { near(f.x.p[i],p[i]*0.5,1e-6); near(f.x.v[i],v[i]*0.5,1e-6); }
    backup=f; float invalid[6]={1,1,1,1,1,0};
    CHECK(eskf_gnss(&f,p,v,invalid)==ESKF_INVALID); same_estimate(&f,&backup,0);
    /* Magnetometer Jacobian sign must reduce a small positive yaw error. */
    init_filter(&f); float error[3]={0,0,0.04f}; eskf_exp(error,f.x.q);
    float before=f.x.q[3]; CHECK(eskf_mag(&f,field)==ESKF_OK); CHECK(fabsf(f.x.q[3])<before);
    backup=f; float disturbed[3]={100,100,100};
    CHECK(eskf_mag(&f,disturbed)==ESKF_REJECTED); same_estimate(&f,&backup,0);
    positive_covariance(&f);
}
static void init_navigation(Navigation *n, uint32_t us) {
    EskfConfig c; eskf_default_config(&c); CHECK(nav_init(n,&c)); init_filter(&n->filter);
    CHECK(nav_start(n,us)==ESKF_OK);
}
static void pressure_quarantine(void) {
    BaroGuard g={0};
    CHECK(baro_guard_step(&g,219.0f,0.02f));
    CHECK(!baro_guard_step(&g,220.0f,0.02f));
    for (unsigned i=0;i<20;i++) CHECK(!baro_guard_step(&g,200.0f,0.1f));
    for (unsigned i=0;i<9;i++) CHECK(!baro_guard_step(&g,180.0f,0.1f));
    CHECK(!baro_guard_step(&g,181.0f,0.01f) && g.clear_s==0.0f);
    for (unsigned i=0;i<9;i++) CHECK(!baro_guard_step(&g,180.0f,0.1f));
    CHECK(baro_guard_step(&g,180.0f,0.1f));
    CHECK(!baro_guard_step(&g,NAN,0.02f));
    for (unsigned i=0;i<100;i++) CHECK(!baro_guard_step(&g,0.0f,0.0f));
    CHECK(!baro_guard_step(&g,0.0f,0.3f) && g.clear_s==0.0f);
    CHECK(!baro_guard_step(&g,0.0f,NAN));
    CHECK(!baro_guard_step(&g,-1.0f,0.01f));
    /* Pressure spikes and sustained offsets cannot move x/P while quarantined,
     * including supersonic horizontal motion with zero vertical velocity. */
    const float speeds[]={220.0f,300.0f,450.0f,700.0f};
    const float pressures[]={10000.0f,60000.0f,101300.0f,110000.0f,120000.0f};
    for (unsigned i=0;i<4;i++) {
        init_filter(&f); f.x.v[0]=speeds[i]; backup=f;
        for (unsigned j=0;j<5;j++) {
            CHECK(eskf_baro(&f,pressures[j])==ESKF_REJECTED);
            same_estimate(&f,&backup,0);
        }
        CHECK(f.baro_guard.blocked);
    }
    init_filter(&f); f.x.v[0]=219.95f;
    EskfImu accelerating=rest; accelerating.lsm[0]=100.0f;
    CHECK(eskf_predict(&f,&accelerating)==ESKF_OK && f.baro_guard.blocked);
    f.x.v[0]=180.0f;
    for (unsigned i=0;i<999;i++) CHECK(eskf_predict(&f,&rest)==ESKF_OK && f.baro_guard.blocked);
    /* Floating-point accumulation may delay clearance by a tick, never advance it. */
    for (unsigned i=0;i<3;i++) CHECK(eskf_predict(&f,&rest)==ESKF_OK);
    CHECK(!f.baro_guard.blocked && eskf_baro(&f,101325)==ESKF_OK);
    init_filter(&f); f.config.gate_gnss=1e9f;
    const float p[3]={0}, v[3]={400,0,0}, variance[6]={1,1,1,0.001f,0.001f,0.001f};
    CHECK(eskf_gnss(&f,p,v,variance)==ESKF_OK && f.baro_guard.blocked);
}
static void quarantine_replay(void) {
    init_navigation(&immediate,1000u); init_navigation(&delayed,1000u);
    immediate.filter.config.gate_gnss=delayed.filter.config.gate_gnss=1e9f;
    immediate.filter.x.v[0]=delayed.filter.x.v[0]=219.0f;
    immediate.history[0].estimate.x=immediate.filter.x;
    delayed.history[0].estimate.x=delayed.filter.x;
    EskfImu accelerating=rest; accelerating.lsm[0]=100.0f;
    for (unsigned i=1;i<=30;i++) {
        CHECK(nav_predict(&immediate,1000u+i*1000u,&accelerating)==ESKF_OK);
        CHECK(nav_predict(&delayed,1000u+i*1000u,&accelerating)==ESKF_OK);
        if (i>20) {
            CHECK(nav_baro(&delayed,101300)==ESKF_REJECTED);
            CHECK(!delayed.history[delayed.head].observations[0].pressure_trusted);
        }
    }
    const float p[3]={0}, v[3]={190,0,0}, variance[6]={1,1,1,0.0001f,0.0001f,0.0001f};
    CHECK(nav_gnss_begin(&immediate,1000,p,v,variance)==ESKF_OK);
    CHECK(nav_gnss_begin(&delayed,1000,p,v,variance)==ESKF_OK);
    CHECK(!delayed.replay.baro_guard.blocked); /* Corrected trajectory stays below the block speed. */
    CHECK(nav_replay_advance(&immediate,64)==ESKF_OK);
    CHECK(nav_replay_advance(&delayed,64)==ESKF_OK);
    same_estimate(&immediate.filter,&delayed.filter,0);
    CHECK(delayed.filter.baro_guard.blocked); /* Commit cannot erase the live quarantine. */
    init_navigation(&delayed,1000);
    delayed.filter.baro_guard=(BaroGuard){.blocked=true,.clear_s=0.5f};
    delayed.history[0].estimate.baro_guard=delayed.filter.baro_guard;
    CHECK(nav_predict(&delayed,2000,&rest)==ESKF_OK);
    const float zero[3]={0};
    CHECK(nav_gnss_begin(&delayed,1000,zero,zero,variance)==ESKF_OK);
    near(delayed.replay.baro_guard.clear_s,0.5,1e-7);
    CHECK(nav_replay_advance(&delayed,64)==ESKF_OK);
    near(delayed.filter.baro_guard.clear_s,0.501,1e-7);
    /* Observer-origin exclusions survive even when ESKF speed itself is low. */
    init_navigation(&immediate,1000); init_navigation(&delayed,1000);
    for (unsigned i=1;i<=20;i++) {
        CHECK(nav_predict(&immediate,1000u+i*1000u,&rest)==ESKF_OK);
        CHECK(nav_predict(&delayed,1000u+i*1000u,&rest)==ESKF_OK);
        if (i%5==0) {
            backup=delayed.filter;
            CHECK(nav_baro_qualified(&delayed,101300,false)==ESKF_REJECTED);
            same_estimate(&delayed.filter,&backup,0);
            CHECK(!delayed.filter.baro_guard.blocked);
            CHECK(!delayed.history[delayed.head].observations[0].pressure_trusted);
        }
    }
    CHECK(nav_gnss_begin(&immediate,1000,zero,zero,variance)==ESKF_OK);
    CHECK(nav_gnss_begin(&delayed,1000,zero,zero,variance)==ESKF_OK);
    CHECK(nav_replay_advance(&immediate,64)==ESKF_OK);
    CHECK(nav_replay_advance(&delayed,64)==ESKF_OK);
    same_estimate(&immediate.filter,&delayed.filter,0);
}
static void coupled_gnss_reference(void) {
    init_filter(&f);
    double u[15], d[6], inverse[6][6], gain[15][6]={0}, dx[15]={0}, post[15][15];
    const float p[3]={0.1f,-0.2f,0.3f}, v[3]={-0.1f,0.2f,-0.3f};
    float variance[6]; double denominator=1;
    for (unsigned i=0;i<15;i++) u[i]=0.03125*(double)(i+1); /* exact binary fractions */
    for (unsigned i=0;i<15;i++) for (unsigned j=0;j<15;j++) f.p[i][j]=(float)((i==j ? 1.0 : 0.0)+u[i]*u[j]);
    for (unsigned i=0;i<6;i++) { variance[i]=0.5f+0.25f*(float)i; d[i]=1.0+variance[i]; denominator+=u[i]*u[i]/d[i]; }
    /* Independent analytic inverse of diagonal + rank-one S (Sherman-Morrison). */
    for (unsigned i=0;i<6;i++) for (unsigned j=0;j<6;j++) inverse[i][j]=(i==j ? 1.0/d[i] : 0.0)-u[i]*u[j]/(d[i]*d[j]*denominator);
    for (unsigned i=0;i<15;i++) for (unsigned j=0;j<6;j++) {
        for (unsigned k=0;k<6;k++) gain[i][j]+=f.p[i][k]*inverse[k][j];
        dx[i]+=gain[i][j]*(j<3 ? p[j] : v[j-3]);
    }
    for (unsigned i=0;i<15;i++) for (unsigned j=0;j<15;j++) {
        post[i][j]=f.p[i][j];
        for (unsigned k=0;k<6;k++) post[i][j]-=gain[i][k]*f.p[k][j];
    }
    double g[15][15]={0}, tmp[15][15]={0};
    for (unsigned i=0;i<15;i++) g[i][i]=1;
    g[6][7]=0.5*dx[8]; g[6][8]=-0.5*dx[7]; g[7][6]=-0.5*dx[8];
    g[7][8]=0.5*dx[6]; g[8][6]=0.5*dx[7]; g[8][7]=-0.5*dx[6];
    for (unsigned i=0;i<15;i++) for (unsigned j=0;j<15;j++) for (unsigned k=0;k<15;k++) tmp[i][j]+=g[i][k]*post[k][j];
    CHECK(eskf_gnss(&f,p,v,variance)==ESKF_OK);
    for (unsigned i=0;i<15;i++) for (unsigned j=0;j<15;j++) {
        double expected=0; for (unsigned k=0;k<15;k++) expected+=tmp[i][k]*g[j][k];
        near(f.p[i][j],expected,5e-7);
    }
    for (unsigned i=0;i<3;i++) {
        near(f.x.p[i],dx[i],1e-7); near(f.x.v[i],dx[i+3],1e-7);
        near(f.x.bg[i],dx[i+9],1e-7); near(f.x.ba[i],dx[i+12],1e-7);
    }
    positive_covariance(&f);
}
static void magnetic_jacobian(void) {
    float rotation[3]={0.3f,-0.5f,0.2f}, q[4], r[3][3], predicted[3]={0};
    eskf_exp(rotation,q); eskf_rotation(q,r);
    for (unsigned i=0;i<3;i++) for (unsigned j=0;j<3;j++) predicted[i]+=r[j][i]*field[j];
    float h[3][3]={{0,-predicted[2],predicted[1]}, {predicted[2],0,-predicted[0]}, {-predicted[1],predicted[0],0}};
    for (unsigned axis=0;axis<3;axis++) {
        float measurement[2][3]={{0}};
        for (unsigned sign=0;sign<2;sign++) {
            float delta[3]={0},dq[4],qp[4]; delta[axis]=sign ? 0.001f : -0.001f;
            eskf_exp(delta,dq); eskf_multiply(q,dq,qp); eskf_rotation(qp,r);
            for (unsigned i=0;i<3;i++) for (unsigned j=0;j<3;j++) measurement[sign][i]+=r[j][i]*field[j];
        }
        for (unsigned i=0;i<3;i++) near((measurement[1][i]-measurement[0][i])/0.002f,h[i][axis],0.007);
    }
}
static void replay(void) {
    const float p[3]={0.2f,-0.3f,0.1f}, v[3]={0.1f,-0.1f,0.02f}, var[6]={1,1,2,0.1f,0.1f,0.1f};
    uint32_t start=UINT32_MAX-80000u; /* time rollover during the simulation */
    uint32_t target=start+100000u;
    for (unsigned latency=35;latency<=60;latency+=25) {
    init_navigation(&immediate,start); init_navigation(&delayed,start);
    for (unsigned i=1; i<=180; i++) {
        EskfImu u=rest; u.gyro[2]=0.03f; u.lsm[0]=0.2f;
        if (i>=105 && i<110) { u.lsm[0]=15.0f*ESKF_GRAVITY; u.adxl[0]=20.0f*ESKF_GRAVITY; u.adxl[2]=-ESKF_GRAVITY; u.adxl_valid=true; }
        uint32_t us=start+i*1000;
        CHECK(nav_predict(&immediate,us,&u)==ESKF_OK); CHECK(nav_predict(&delayed,us,&u)==ESKF_OK);
        if (i%10==0) {
            CHECK(nav_baro(&immediate,101324.0f)==ESKF_OK); CHECK(nav_baro(&delayed,101324.0f)==ESKF_OK);
            CHECK(nav_mag(&immediate,field)==ESKF_OK); CHECK(nav_mag(&delayed,field)==ESKF_OK);
        }
        if (i==100) {
            CHECK(nav_gnss_begin(&immediate,target,p,v,var)==ESKF_OK);
            CHECK(nav_replay_advance(&immediate,4)==ESKF_OK);
        }
        if (i==100+latency) CHECK(nav_gnss_begin(&delayed,target,p,v,var)==ESKF_OK);
        if (delayed.replay_active) {
            EskfResult result=nav_replay_advance(&delayed,4);
            CHECK(result==ESKF_OK || result==ESKF_BUSY);
        }
    }
    CHECK(!delayed.replay_active); same_estimate(&immediate.filter,&delayed.filter,1e-6f);
    CHECK(nav_gnss_begin(&delayed,target,p,v,var)==ESKF_STALE);
    CHECK(nav_gnss_begin(&delayed,start,p,v,var)==ESKF_STALE);
    CHECK(nav_gnss_begin(&delayed,start+200000,p,v,var)==ESKF_STALE);
    positive_covariance(&delayed.filter);
    }
    /* Replay expiry and NIS rejection leave live state untouched. */
    init_navigation(&delayed,0);
    for (unsigned i=1; i<=50; i++) CHECK(nav_predict(&delayed,i*1000,&rest)==ESKF_OK);
    backup=delayed.filter; float absurd[3]={1e6f,1e6f,1e6f};
    CHECK(nav_gnss_begin(&delayed,10000,absurd,v,var)==ESKF_REJECTED); same_estimate(&delayed.filter,&backup,0);
    CHECK(nav_gnss_begin(&delayed,11000,p,v,var)==ESKF_OK);
    for (unsigned i=51; i<=80; i++) CHECK(nav_predict(&delayed,i*1000,&rest)==ESKF_OK);
    backup=delayed.filter;
    CHECK(nav_replay_advance(&delayed,4)==ESKF_STALE); same_estimate(&delayed.filter,&backup,0);
}
static void put(uint8_t *p, uint32_t v) { for (unsigned i=0; i<4; i++) p[i]=(uint8_t)(v>>(8*i)); }
static void pvt_inputs(void) {
    uint8_t pvt[92]={0}; pvt[20]=3; pvt[21]=1; pvt[11]=7;
    put(pvt+28,450000000); put(pvt+24,1799999999); put(pvt+32,123000);
    put(pvt+40,1200); put(pvt+44,2400); put(pvt+68,200);
    NavOrigin o={0}; CHECK(nav_origin_set(&o,pvt));
    float p[3],v[3],var[6]; CHECK(nav_pvt_measurement(&o,pvt,p,v,var));
    near(p[0],0,0); near(p[1],0,0); near(p[2],0,0);
    put(pvt+28,450000001); put(pvt+24,(uint32_t)-1799999999); put(pvt+32,124000);
    put(pvt+48,1000); put(pvt+52,(uint32_t)-2000); put(pvt+56,3000);
    CHECK(nav_pvt_measurement(&o,pvt,p,v,var));
    near(p[0],0.011113,1e-5); near(p[1],0.01577,1e-5); near(p[2],-1,1e-6);
    near(v[0],1,1e-6); near(v[1],-2,1e-6); near(v[2],3,1e-6);
    near(var[0],1.44,1e-6); near(var[2],5.76,1e-6); near(var[5],0.04,1e-7);
    pvt[21]=0; CHECK(!nav_pvt_measurement(&o,pvt,p,v,var)); pvt[21]=1;
    NavTime c={0}; uint32_t epoch, pps=UINT32_MAX-15000u;
    put(pvt,604799000); CHECK(nav_time_anchor(&c,pvt,pps,pps+35000u));
    CHECK(nav_time_epoch(&c,604799100,pps+130000u,&epoch)); CHECK(epoch==pps+100000u);
    CHECK(!nav_time_epoch(&c,604799200,pps+130000u,&epoch));
    put(pvt,0); CHECK(nav_time_anchor(&c,pvt,pps+1000000u,pps+1030000u));
    CHECK(nav_time_epoch(&c,0,pps+1030000u,&epoch)); CHECK(epoch==pps+1000000u);
    CHECK(!nav_time_anchor(&c,pvt,pps+1000000u,pps+1030000u));
    CHECK(!nav_time_epoch(&c,100,pps+1900000u,&epoch));
    put(pvt,30000); CHECK(nav_time_anchor(&c,pvt,pps+31000000u,pps+31030000u));
    CHECK(nav_time_epoch(&c,30000,pps+31030000u,&epoch));
    /* A queued packet that completed before the current PPS cannot label it. */
    NavTime unanchored={0};
    CHECK(!nav_time_anchor(&unanchored,pvt,pps+32000000u,pps+31030000u));
    NavTime recent={0};
    put(pvt,0); CHECK(nav_time_anchor(&recent,pvt,0,30000));
    put(pvt,700000); CHECK(!nav_time_anchor(&recent,pvt,0,30000));
    CHECK(!recent.candidate && recent.itow_ms==0);
    put(pvt,701000); CHECK(!nav_time_anchor(&recent,pvt,1000000,1030000));
    CHECK(!recent.candidate && recent.itow_ms==0); /* Huge GPS jump cannot bypass fresh-anchor protection. */
    /* Long outage recovery requires two fresh, coherent forward PPS labels. */
    put(pvt,700000); CHECK(!nav_time_anchor(&c,pvt,pps+701000000u,pps+701030000u));
    CHECK(c.candidate && c.itow_ms==30000u);
    CHECK(!nav_time_epoch(&c,700000,pps+701030000u,&epoch));
    put(pvt,701000); CHECK(nav_time_anchor(&c,pvt,pps+702000000u,pps+702030000u));
    CHECK(!c.candidate && nav_time_epoch(&c,701000,pps+702030000u,&epoch));
    CHECK(epoch==pps+702000000u);
    /* Receiver-time discontinuity, backwards replay and duplicate PPS cannot
     * masquerade as the second qualifying anchor. */
    put(pvt,1400000); CHECK(!nav_time_anchor(&c,pvt,pps+1401000000u,pps+1401030000u));
    put(pvt,1401000); CHECK(!nav_time_anchor(&c,pvt,pps+1401000000u,pps+1401030000u));
    put(pvt,700000); CHECK(!nav_time_anchor(&c,pvt,pps+1402000000u,pps+1402030000u));
    CHECK(!c.candidate && c.itow_ms==701000u);
    EskfImu u={0}; const int32_t raw[3]={1,2,3}; nav_lsm_body(raw,raw,&u);
    CHECK(u.gyro[0]>0 && u.gyro[1]<0 && u.gyro[2]<0);
    nav_adxl_body(raw,v); CHECK(v[0]<0 && v[1]>0 && v[2]<0);
    const int32_t mag[3]={131073,131074,131075}; nav_mmc_body(mag,v);
    near(v[0],-200.0/16384,1e-8); near(v[1],-100.0/16384,1e-8);
    const int32_t corrupt_mag[3]={INT32_MIN,INT32_MAX,0}; nav_mmc_body(corrupt_mag,v);
    CHECK(isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]));
}
static void endurance(void) {
    init_filter(&f);
    const float zero[3]={0}, var[6]={1,1,2,0.1f,0.1f,0.1f};
    for (unsigned i=1; i<=10000; i++) {
        CHECK(eskf_predict(&f,&rest)==ESKF_OK);
        if (i%10==0) CHECK(eskf_mag(&f,field)==ESKF_OK);
        if (i%20==0) CHECK(eskf_baro(&f,101325)==ESKF_OK);
        if (i%100==0) CHECK(eskf_gnss(&f,zero,zero,var)==ESKF_OK);
        if (i%100==0) positive_covariance(&f);
    }
    for (unsigned i=0; i<3; i++) { near(f.x.p[i],0,1e-6); near(f.x.v[i],0,1e-6); }
}
static void geodesy_reference(void) {
    const double rad=3.14159265358979323846/180.0, e2=0.00669437999014;
    uint8_t pvt[92]={0}; pvt[20]=3; pvt[21]=1;
    put(pvt+40,1200); put(pvt+44,2400); put(pvt+68,100);
    put(pvt+28,450000000); put(pvt+24,(uint32_t)-1200000000); put(pvt+32,200000);
    NavOrigin origin={0}; CHECK(nav_origin_set(&origin,pvt));
    const int32_t offsets[3][3]={{0,0,2000000},{180000,250000,2000000},{-180000,-250000,-100000}};
    double s0=sin(45*rad),c0=cos(45*rad),sl0=sin(-120*rad),cl0=cos(-120*rad),r0=6378137.0/sqrt(1-e2*s0*s0);
    double ecef0[3]={(r0+200)*c0*cl0,(r0+200)*c0*sl0,(r0*(1-e2)+200)*s0};
    for (unsigned sample=0;sample<3;sample++) {
        int32_t lat=450000000+offsets[sample][0], lon=-1200000000+offsets[sample][1], height=200000+offsets[sample][2];
        put(pvt+28,(uint32_t)lat); put(pvt+24,(uint32_t)lon); put(pvt+32,(uint32_t)height);
        double s=sin((double)lat*1e-7*rad),c=cos((double)lat*1e-7*rad),sl=sin((double)lon*1e-7*rad),cl=cos((double)lon*1e-7*rad);
        double rn=6378137.0/sqrt(1-e2*s*s),alt=(double)height*0.001;
        double d[3]={(rn+alt)*c*cl-ecef0[0],(rn+alt)*c*sl-ecef0[1],(rn*(1-e2)+alt)*s-ecef0[2]};
        float p[3],v[3],variance[6]; CHECK(nav_pvt_measurement(&origin,pvt,p,v,variance));
        near(p[0],-s0*cl0*d[0]-s0*sl0*d[1]+c0*d[2],0.002);
        near(p[1],-sl0*d[0]+cl0*d[1],0.002);
        near(p[2],-c0*cl0*d[0]-c0*sl0*d[1]-s0*d[2],0.002);
    }
}
static void flight_envelope(void) {
    init_filter(&f);
    const float dt=1.0f/960.0f, vertical[3]={0,1.57079632679f,0};
    float rail[4]; eskf_exp(vertical,rail); memcpy(f.x.q,rail,sizeof rail);
    double height=0,speed=0;
    const float var[6]={1,1,2,0.1f,0.1f,0.1f}; bool saw_high_g=false;
    for (unsigned i=0;i<57600;i++) {
        float t=(float)i*dt;
        float up=t<1.0f ? 0.0f : t<2.5f ? 200.0f : t<14.5f ? -25.0f : t<24.5f ? -5.0f : 0.0f;
        height+=speed*dt+0.5*(double)up*dt*dt; speed+=(double)up*dt;
        EskfImu imu={.dt=dt,.gyro={1,0,0},.adxl_valid=true};
        imu.adxl[0]=up+ESKF_GRAVITY;
        imu.lsm[0]=fminf(16.0f*ESKF_GRAVITY,imu.adxl[0]);
        CHECK(eskf_predict(&f,&imu)==ESKF_OK); saw_high_g=saw_high_g || f.high_g;
        if (i%5==0) {
            float roll[3]={(float)(i+1)*dt,0,0},dq[4],q[4],r[3][3],m[3]={0};
            eskf_exp(roll,dq); eskf_multiply(rail,dq,q); eskf_rotation(q,r);
            for (unsigned row=0;row<3;row++) for (unsigned col=0;col<3;col++) m[row]+=r[col][row]*field[col];
            CHECK(eskf_mag(&f,m)==ESKF_OK);
        }
        if (i%19==0) {
            float pressure=101325.0f*expf(-(float)height*ESKF_GRAVITY/(287.05f*288.15f));
            CHECK(eskf_baro(&f,pressure)==(f.baro_guard.blocked ? ESKF_REJECTED : ESKF_OK));
        }
        if (i%96==0 && (t<8 || t>12)) {
            float p[3]={0,0,-(float)height},v[3]={0,0,-(float)speed};
            CHECK(eskf_gnss(&f,p,v,var)==ESKF_OK);
        }
        if (i%960==0) positive_covariance(&f);
    }
    CHECK(saw_high_g && !f.high_g);
    near(f.x.p[2],-height,0.05); near(f.x.v[2],-speed,0.01); positive_covariance(&f);
}
int main(void) {
    alignment(); prediction_reference(); handoff(); update_reference(); coupled_gnss_reference();
    magnetic_jacobian(); replay(); pressure_quarantine(); quarantine_replay();
    pvt_inputs(); geodesy_reference(); endurance(); flight_envelope();
    printf("ESKF numerical, alignment, handoff, replay and PPS checks passed; Navigation=%zu bytes\n",sizeof(Navigation));
    return 0;
}
