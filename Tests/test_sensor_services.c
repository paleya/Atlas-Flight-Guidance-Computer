/* Run the production task loops against scripted buses and a virtual clock. */
#include "runtime.h"
#include "serial.h"
#include "ubx.h"
#include "onboard.h"
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"sensor service line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static jmp_buf finished;
static uint32_t tick,generation;
static Phase phase=CALIBRATION;
static unsigned workers,attempts,baro_polls,hub_polls,fixes,forwarded;
static int statuses[DEV_ADC+1];
static uint32_t sent_at[8],last_baro;
static uint8_t incoming[512];
static unsigned read_index,write_index;
static bool environment;
static TestTimer timer;
TIM_HandleTypeDef htim2={.Instance=&timer};
volatile uint32_t imu_edges;
void ReadEnvironmentTask(void *);
void ReadGnssTask(void *);

uint32_t HAL_GetTick(void) { return tick; }
Phase current_phase(void) { return phase; }
uint32_t setup_generation(void) { return generation; }
void service_alive(Service s) { CHECK(s==TASK_ENV || s==TASK_GNSS); }
void set_device_status(Device d,int status) { statuses[d]=status; }
bool calibration_work_begin(void) { if (phase!=CALIBRATION) return false; workers++; return true; }
void calibration_work_end(void) { CHECK(workers); workers--; }
bool ms_start(void) { last_baro=tick; return true; }
bool ms_poll(void) {
    if (phase!=CALIBRATION) CHECK(tick-last_baro<=3u);
    last_baro=tick; baro_polls++; return true;
}
int bno_start(void) {
    CHECK(workers==1 && phase==CALIBRATION);
    attempts++;
    if (attempts==1) { tick+=4000; return -1; }
    CHECK(attempts==2); return 0;
}
int bno_poll(void) { hub_polls++; return tick>=16000 ? -2 : 0; }
uint32_t serial_drops(Port p) { CHECK(p==PORT_GNSS); return 0; }
bool serial_write(Port p,const uint8_t *bytes,size_t n) {
    CHECK(p==PORT_GNSS && n<=UBX_CONFIG_CAPACITY && bytes[2]==6 && bytes[3]==0x8a);
    CHECK(attempts<8); sent_at[attempts++]=tick; return true;
}
bool serial_gnss_pop(uint8_t *b,uint32_t *us) {
    if (read_index==write_index) { read_index=write_index=0; return false; }
    *b=incoming[read_index++]; *us=tick*1000; return true;
}
void publish(Record *r) { if (r->kind==GNSS) fixes++; }
void estimator_pvt(const uint8_t p[92],uint32_t arrival,uint32_t pps,bool have_pps) {
    (void)p; (void)arrival; (void)pps; (void)have_pps; forwarded++;
}
void estimator_background(void) {}
void estimator_replay_timing(uint32_t us) { (void)us; }
static void message(uint8_t cls,uint8_t id,const uint8_t *payload,unsigned n,bool corrupt) {
    CHECK(write_index+n+8<sizeof incoming);
    uint8_t *p=incoming+write_index;
    p[0]=0xb5; p[1]=0x62; p[2]=cls; p[3]=id; p[4]=(uint8_t)n; p[5]=0;
    memcpy(p+6,payload,n);
    uint8_t a=0,b=0;
    for (unsigned i=2;i<n+6;i++) { a+=p[i]; b+=a; }
    p[n+6]=a; p[n+7]=corrupt ? (uint8_t)(b^1) : b;
    write_index+=n+8;
}
void osDelay(uint32_t ms) {
    uint32_t before=tick; tick+=ms; timer.CNT=tick*1000;
    if (environment) {
        CHECK(!workers);
        if (tick>=18000) phase=ON_PAD;
        if (tick>=20000) phase=BOOST;
        if (tick>=30000) phase=COAST;
        if (tick>=40000) phase=DESCENT;
        if (tick>=45000) longjmp(finished,1);
        return;
    }
    const uint8_t config[]={6,0x8a},unrelated[]={6,1};
    if (before<100 && tick>=100) {
        CHECK(attempts==1 && statuses[DEV_GNSS]==2);
        message(5,1,config,2,true); /* A bad checksum must not accept configuration. */
        message(5,1,unrelated,2,false);
    }
    if (before<200 && tick>=200) {
        CHECK(statuses[DEV_GNSS]==2);
        message(5,0,config,2,false);
    }
    if (before<4000 && tick>=4000) CHECK(attempts==1 && statuses[DEV_GNSS]==3);
    if (before<5100 && tick>=5100) {
        CHECK(attempts==2 && statuses[DEV_GNSS]==2);
        message(5,1,config,2,false);
    }
    if (before<5400 && tick>=5400) {
        CHECK(statuses[DEV_GNSS]==0); generation++;
    }
    if (before<5500 && tick>=5500) {
        CHECK(attempts==3 && statuses[DEV_GNSS]==2);
        message(5,1,config,2,false);
    }
    if (tick<5600 && before/100!=tick/100) {
        uint8_t pvt[PVT_BYTES]={0}; message(1,7,pvt,sizeof pvt,false);
    }
    if (before<8700 && tick>=8700) CHECK(statuses[DEV_GNSS]==1);
    if (tick>=11000) longjmp(finished,1);
}
int main(int argc,char **argv) {
    environment=argc>1 && !strcmp(argv[1],"environment");
    if (!setjmp(finished)) {
        if (environment) ReadEnvironmentTask(NULL); else ReadGnssTask(NULL);
        CHECK(false);
    }
    if (environment) {
        CHECK(attempts==2 && baro_polls>19000 && hub_polls>500 && statuses[DEV_BNO]==-2);
    } else {
        CHECK(attempts==4 && sent_at[0]==0 && sent_at[1]>=5000 && sent_at[2]>=5400);
        CHECK(sent_at[3]-sent_at[2]>=5000 && statuses[DEV_GNSS]==2);
        CHECK(fixes>50 && fixes==forwarded && gnss_bad==1);
    }
    puts("sensor service recovery, acknowledgment and phase scheduling checks passed");
    return 0;
}
