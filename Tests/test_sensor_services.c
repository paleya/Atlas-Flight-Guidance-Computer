/* Run the production task loops against scripted buses and a virtual clock. */
#include "runtime.h"
#include "serial.h"
#include "ubx.h"
#include "onboard.h"
#include "devices.h"
#include "atlas_bno085.h"
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"sensor service line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static jmp_buf finished;
static uint32_t tick,generation;
static Phase phase=CALIBRATION;
static unsigned workers,attempts,fixes,forwarded;
static unsigned gnss_no_fix, gnss_3d;
static uint32_t last_gnss_packet;
static unsigned outage_step;
static bool capture_test;
static unsigned capture_step;
static uint32_t queued_capture,forwarded_capture;
static uint32_t gnss_tx_done_us;
static int statuses[DEV_ADC+1];
static uint32_t sent_at[8];
static uint8_t incoming[512];
static uint32_t incoming_capture[512];
static unsigned read_index,write_index;
static bool environment;
static bool sensor_boundary_test;
static bool gnss_flood_test;
static unsigned flood_bytes, flood_passes;
static unsigned silent_hub_streams;
static TestTimer timer;
TIM_HandleTypeDef htim2={.Instance=&timer};
I2C_HandleTypeDef hi2c1;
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
/* Only the pressure transducer and SH-2 transport are simulated. The real
 * pressure driver and BNO report callbacks deliver rows to the sink below. */
enum { RUN_SECONDS=45, PRESSURE_FAIL_MS=14500, PRESSURE_REPLIES_MS=17000,
       PRESSURE_RETURN_MS=19000, HUB_FAIL_MS=26000 };
static const uint16_t prom[]={0,40127,36924,23317,23282,33464,28312,0};
static const sh2_SensorId_t hub_ids[]={
    SH2_RAW_ACCELEROMETER, SH2_RAW_GYROSCOPE, SH2_RAW_MAGNETOMETER, SH2_ROTATION_VECTOR
};
static unsigned pressure_rows[RUN_SECONDS],hub_rows[RUN_SECONDS][4],prom_rows,corrupt_prom_reads;
static uint32_t pressure_ready,last_pressure,last_hub_report,conversion_delay,pressure_read_delay;
static unsigned reports_enabled,pressure_updates;
static uint8_t last_command,conversion;

static bool pressure_absent(void) {
    return tick>=PRESSURE_FAIL_MS && tick<PRESSURE_REPLIES_MS;
}
int HAL_I2C_Master_Transmit(I2C_HandleTypeDef *bus,uint16_t address,uint8_t *data,
                            uint16_t count,uint32_t timeout) {
    CHECK(bus==&hi2c1 && address==(0x77<<1) && count==1 && timeout>0);
    if (pressure_absent()) return 1;
    last_command=*data;
    if (*data==0x1e) conversion=0;
    if (*data==0x48 || *data==0x58) {
        tick+=conversion_delay;
        conversion=*data;
        pressure_ready=tick+10;
    }
    return HAL_OK;
}
int HAL_I2C_Master_Receive(I2C_HandleTypeDef *bus,uint16_t address,uint8_t *data,
                           uint16_t count,uint32_t timeout) {
    CHECK(bus==&hi2c1 && address==(0x77<<1) && timeout>0);
    if (pressure_absent()) return 1;
    if (count==2) {
        CHECK(last_command>=0xa0 && last_command<=0xae && !(last_command&1));
        uint16_t value=prom[(last_command-0xa0)/2];
        if (tick>=PRESSURE_REPLIES_MS && tick<PRESSURE_RETURN_MS && last_command==0xa2) {
            value^=2; /* Device responds, but the calibration CRC no longer matches. */
            corrupt_prom_reads++;
        }
        data[0]=(uint8_t)(value>>8);
        data[1]=(uint8_t)value;
    } else {
        CHECK(count==3 && last_command==0 && (conversion==0x48 || conversion==0x58));
        CHECK(tick>=pressure_ready);
        tick+=pressure_read_delay;
        uint32_t raw=conversion==0x48 ? 9085466u : 8569150u;
        if (tick>=PRESSURE_RETURN_MS) raw+=100;
        data[0]=(uint8_t)(raw>>16);
        data[1]=(uint8_t)(raw>>8);
        data[2]=(uint8_t)raw;
    }
    return HAL_OK;
}
AtlasStatus AtlasBno085_Init(AtlasBno085 *hub,I2C_HandleTypeDef *bus,TIM_HandleTypeDef *clock,
                             AtlasBno085SampleCallback callback,void *context) {
    CHECK(workers==1 && phase==CALIBRATION && bus==&hi2c1 && clock==&htim2);
    if (!sensor_boundary_test) {
        if (++attempts==1) { tick+=4000; return ATLAS_ERROR_TIMEOUT; }
        CHECK(attempts==2);
    }
    hub->sample_callback=callback;
    hub->sample_context=context;
    return ATLAS_OK;
}
void AtlasBno085_Deinit(AtlasBno085 *hub) { hub->sample_callback=NULL; reports_enabled=0; }
void AtlasBno085_OnInterrupt(AtlasBno085 *hub) { (void)hub; }
AtlasStatus AtlasBno085_EnableReport(AtlasBno085 *hub,sh2_SensorId_t id,uint32_t interval,uint32_t batch) {
    CHECK(hub->sample_callback && reports_enabled<4 && id==hub_ids[reports_enabled]);
    CHECK(interval==50000 && !batch);
    reports_enabled++;
    return ATLAS_OK;
}
AtlasStatus AtlasBno085_Service(AtlasBno085 *hub) {
    CHECK(reports_enabled==4);
    if (tick>=HUB_FAIL_MS) return ATLAS_ERROR_IO;
    if (tick-last_hub_report<50) return ATLAS_OK;
    last_hub_report=tick;
    for (unsigned i=0;i<4;i++) {
        if (silent_hub_streams & (1u<<i)) continue;
        sh2_SensorValue_t s={.sensorId=hub_ids[i],.status=2};
        switch (s.sensorId) {
        case SH2_RAW_ACCELEROMETER: s.un.rawAccelerometer=(sh2_RawAccelerometer_t){.x=1,.timestamp=tick*1000}; break;
        case SH2_RAW_GYROSCOPE: s.un.rawGyroscope=(sh2_RawGyroscope_t){.x=2,.timestamp=tick*1000}; break;
        case SH2_RAW_MAGNETOMETER: s.un.rawMagnetometer=(sh2_RawMagnetometer_t){.x=3,.timestamp=tick*1000}; break;
        default: s.un.rotationVector.real=1.0f; break;
        }
        hub->sample_callback(hub->sample_context,&s);
    }
    return ATLAS_OK;
}
void estimator_pressure(const Record *r,uint32_t sample_us) { (void)r; (void)sample_us; pressure_updates++; }
void publish_pressure(Record *r) {
    CHECK(r->kind==PRESSURE && !pressure_absent() && tick/1000<RUN_SECONDS);
    int32_t offset=tick>=PRESSURE_RETURN_MS ? 100 : 0;
    CHECK(r->value[0]==9085466+offset && r->value[1]==8569150+offset);
    if (!offset) CHECK(r->value[2]==100009 && r->value[3]==2007);
    if (phase!=CALIBRATION) CHECK(tick-last_pressure<=22);
    last_pressure=tick;
    pressure_rows[tick/1000]++;
}
uint32_t serial_drops(Port p) { CHECK(p==PORT_GNSS); return 0; }
bool serial_write(Port p,const uint8_t *bytes,size_t n) {
    CHECK(p==PORT_GNSS && n<=UBX_CONFIG_CAPACITY && bytes[2]==6 && bytes[3]==0x8a);
    /* Model the 8N1 wire interval at the configured 38400 baud. */
    gnss_tx_done_us=timer.CNT+(uint32_t)((n*10000000u+38399u)/38400u);
    CHECK(attempts<8); sent_at[attempts++]=tick; return true;
}
bool serial_gnss_tx_completed(uint32_t *sent_us) {
    if ((int32_t)(timer.CNT-gnss_tx_done_us)<0) return false;
    *sent_us=gnss_tx_done_us;
    return true;
}
bool serial_gnss_pop(uint8_t *b,uint32_t *us) {
    if (gnss_flood_test) {
        CHECK(++flood_bytes <= 256); /* Fail deterministically instead of hanging without a budget. */
        *b=0; *us=timer.CNT; return true;
    }
    if (read_index==write_index) { read_index=write_index=0; return false; }
    *us=capture_test ? incoming_capture[read_index] : tick*1000;
    *b=incoming[read_index++]; return true;
}
void publish(Record *r) {
    if (r->kind==PRESSURE_PROM) {
        for (unsigned i=0;i<8;i++) CHECK(r->value[i]==prom[i]);
        prom_rows++;
        return;
    }
    if (r->kind>=BNO_ACCEL && r->kind<=BNO_ROTATION) {
        unsigned i=(unsigned)(r->kind-BNO_ACCEL);
        CHECK(tick/1000<RUN_SECONDS && tick==last_hub_report);
        if (r->kind==BNO_ROTATION) CHECK(r->value[3]==16384 && r->value[4]==2);
        else {
            CHECK(r->value[0]==(int32_t)i+1);
            CHECK(r->value[r->kind==BNO_GYRO ? 5 : 4]==(int32_t)(tick*1000));
        }
        hub_rows[tick/1000][i]++;
        return;
    }
    if (r->kind != GNSS) return;
    fixes++;
    last_gnss_packet=tick;
    if (r->pvt[20] == 3 && (r->pvt[21] & 1)) gnss_3d++;
    else gnss_no_fix++;
}
void estimator_pvt(const uint8_t p[92],uint32_t arrival,uint32_t pps,bool have_pps) {
    (void)p; (void)pps; (void)have_pps; forwarded_capture=arrival; forwarded++;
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
static void captured_message(uint8_t cls,uint8_t id,const uint8_t *payload,unsigned n,
                             uint32_t capture_us) {
    unsigned first=write_index;
    message(cls,id,payload,n,false);
    for (unsigned i=first;i<write_index;i++) incoming_capture[i]=capture_us;
}
static void captured_fix(uint32_t capture_us) {
    uint8_t pvt[PVT_BYTES]={0}; pvt[20]=3; pvt[21]=1;
    queued_capture=capture_us;
    captured_message(1,7,pvt,sizeof pvt,capture_us);
}
static void capture_delay(void) {
    const uint8_t config[]={6,0x8a};
    CHECK(fixes==forwarded);
    switch (capture_step++) {
    case 0:
        CHECK(gnss_bad==1 && !fixes && statuses[DEV_GNSS]==2);
        CHECK((int32_t)(timer.CNT-gnss_tx_done_us)<0);
        captured_message(5,1,config,sizeof config,timer.CNT);
        break;
    case 1: {
        CHECK(gnss_bad==1 && !fixes && statuses[DEV_GNSS]==2);
        tick+=40; timer.CNT=tick*1000;
        unsigned first=write_index;
        captured_message(5,1,config,sizeof config,timer.CNT);
        incoming_capture[first]=gnss_tx_done_us-1u; /* Began before TX finished. */
        break;
    }
    case 2:
        CHECK(gnss_bad==1 && !fixes && statuses[DEV_GNSS]==2);
        captured_message(5,1,config,sizeof config,timer.CNT);
        captured_fix(timer.CNT-100000u); /* Inclusive 100 ms boundary. */
        break;
    case 3:
        CHECK(gnss_bad==1 && fixes==1 && statuses[DEV_GNSS]==0);
        CHECK(forwarded_capture==queued_capture);
        tick+=3001; timer.CNT=tick*1000;
        captured_fix(timer.CNT-100001u); /* Backlog must not refresh transport freshness. */
        break;
    case 4:
        CHECK(gnss_bad==2 && fixes==1 && statuses[DEV_GNSS]==1);
        captured_fix(timer.CNT+1u); /* A future capture is not an age of zero. */
        break;
    case 5:
        CHECK(gnss_bad==3 && fixes==1 && statuses[DEV_GNSS]==1);
        captured_fix(timer.CNT);
        break;
    case 6:
        CHECK(gnss_bad==3 && fixes==2 && statuses[DEV_GNSS]==0);
        CHECK(forwarded_capture==queued_capture);
        timer.CNT=50;
        captured_fix(UINT32_MAX-24u); /* Fresh 75 us old sample across TIM2 wrap. */
        break;
    case 7:
        CHECK(gnss_bad==3 && fixes==3 && statuses[DEV_GNSS]==0);
        CHECK(forwarded_capture==UINT32_MAX-24u);
        timer.CNT=75;
        captured_fix(timer.CNT-100001u); /* Stale sample across the same wrap. */
        break;
    default:
        CHECK(capture_step==9 && gnss_bad==4 && fixes==3 && statuses[DEV_GNSS]==0);
        longjmp(finished,1);
    }
}
void osDelay(uint32_t ms) {
    uint32_t before=tick; tick+=ms; timer.CNT=tick*1000;
    if (sensor_boundary_test) return;
    if (gnss_flood_test) {
        CHECK(ms==3 && flood_bytes==256); flood_bytes=0;
        if (++flood_passes==4) longjmp(finished,1);
        return;
    }
    if (environment) {
        CHECK(!workers);
        if (tick==5000) CHECK(statuses[DEV_MS]==0 && statuses[DEV_BNO]==ATLAS_ERROR_TIMEOUT);
        if (tick==16000) CHECK(statuses[DEV_MS]==1 && statuses[DEV_BNO]==ATLAS_OK);
        if (tick==18500) CHECK(corrupt_prom_reads==1 && statuses[DEV_MS]==1 && statuses[DEV_BNO]==ATLAS_OK);
        if (tick==22000) CHECK(statuses[DEV_MS]==0 && statuses[DEV_BNO]==ATLAS_OK);
        if (tick>=23000) phase=ON_PAD;
        if (tick>=25000) phase=BOOST;
        if (tick>=30000) phase=COAST;
        if (tick>=40000) phase=DESCENT;
        if (tick>=45000) longjmp(finished,1);
        return;
    }
    if (capture_test) { CHECK(ms==3); capture_delay(); return; }
    const uint8_t config[]={6,0x8a},unrelated[]={6,1};
    if (outage_step) {
        if (outage_step==1) {
            CHECK(attempts==5 && statuses[DEV_GNSS]==2);
            tick+=40; timer.CNT=tick*1000;
            message(5,1,config,2,false); /* Acknowledge the new request without sending NAV-PVT. */
        } else if (outage_step==2) {
            CHECK(statuses[DEV_GNSS]==1);
            tick=last_gnss_packet+1; /* One full HAL timer period without a new packet. */
            timer.CNT=tick*1000;
        } else if (outage_step==3) {
            CHECK(statuses[DEV_GNSS]==1);
            uint8_t pvt[PVT_BYTES]={0};
            message(1,7,pvt,sizeof pvt,false);
        } else {
            CHECK(statuses[DEV_GNSS]==0);
            longjmp(finished,1);
        }
        outage_step++;
        return;
    }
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
    if (before<10700 && tick>=10700) {
        CHECK(attempts==4 && statuses[DEV_GNSS]==2 && gnss_no_fix==fixes && !gnss_3d);
        message(5,1,config,2,false);
    }
    if (before<10800 && tick>=10800) {
        CHECK(statuses[DEV_GNSS]==1);
        uint8_t pvt[PVT_BYTES]={0};
        pvt[20]=3; pvt[21]=1;
        message(1,7,pvt,sizeof pvt,true);
    }
    if (before<10900 && tick>=10900) {
        CHECK(statuses[DEV_GNSS]==1 && !gnss_3d);
        uint8_t pvt[PVT_BYTES]={0}; /* A real packet with no navigation fix. */
        message(1,7,pvt,sizeof pvt,false);
    }
    if (before<11000 && tick>=11000) {
        CHECK(statuses[DEV_GNSS]==0 && !gnss_3d);
        uint8_t pvt[PVT_BYTES]={0};
        pvt[20]=3; pvt[21]=1; pvt[0]=7;
        message(1,7,pvt,sizeof pvt,false);
        message(1,7,pvt,sizeof pvt,false); /* Repeated observation, two raw packets. */
    }
    if (before<11100 && tick>=11100) {
        CHECK(statuses[DEV_GNSS]==0 && gnss_3d==2);
        uint8_t pvt[PVT_BYTES]={0};
        message(1,7,pvt,sizeof pvt,false);
    }
    if (tick>=11500) {
        tick=UINT32_MAX-1000;
        timer.CNT=tick*1000;
        outage_step=1;
    }
}
static void test_capture_age(void) {
    tick=4294960u; timer.CNT=tick*1000; /* Timer wraps while the request is still sending. */
    attempts=fixes=forwarded=0;
    read_index=write_index=0;
    capture_test=true;
    const uint8_t config[]={6,0x8a};
    /* Even a recent ACK predating this request cannot confirm its setup. */
    captured_message(5,1,config,sizeof config,timer.CNT-1u);
    captured_fix(timer.CNT-100001u);
    if (!setjmp(finished)) { ReadGnssTask(NULL); CHECK(false); }
    CHECK(capture_step==9 && attempts==1);
}
static void test_sensor_boundaries(void) {
    sensor_boundary_test=true;
    CHECK(ms_start());
    tick=14; CHECK(ms_poll()); /* Read temperature, begin pressure conversion. */
    tick=250; CHECK(ms_poll()); /* Resume after a scheduler stall. */
    CHECK(!pressure_rows[0] && conversion==0x58);
    tick=260; CHECK(ms_poll());
    CHECK(!pressure_rows[0]);
    tick=270; CHECK(ms_poll());
    CHECK(pressure_rows[0]==1);
    /* Discard an old temperature conversion too, across the millisecond wrap. */
    tick=UINT32_MAX-25u; CHECK(ms_start());
    tick=100; CHECK(ms_poll()); CHECK(pressure_rows[0]==1 && conversion==0x58);
    tick=110; CHECK(ms_poll()); tick=120; CHECK(ms_poll()); CHECK(pressure_rows[0]==2);

    workers=1; CHECK(bno_start()==ATLAS_OK); workers=0;
    tick=200; CHECK(bno_poll()==ATLAS_OK);
    silent_hub_streams=1u<<3; /* Three live streams cannot mask a missing quaternion stream. */
    for (tick=250;tick<1200;tick+=50) CHECK(bno_poll()==ATLAS_OK);
    CHECK(bno_poll()==ATLAS_ERROR_TIMEOUT && !reports_enabled);
    silent_hub_streams=0;
    workers=1; CHECK(bno_start()==ATLAS_OK); workers=0;
    tick=1250; CHECK(bno_poll()==ATLAS_OK && reports_enabled==4);

    tick=1300;
    conversion_delay=12; /* Delay before the sensor receives each conversion command. */
    CHECK(ms_start() && tick==1316);
    CHECK(ms_poll() && conversion==0x58);
    tick+=9; CHECK(ms_poll() && conversion==0x58);
    tick++; CHECK(ms_poll() && conversion==0x48 && tick==1338);
    CHECK(ms_poll() && conversion==0x48 && !pressure_rows[1]);
    tick+=10; CHECK(ms_poll() && conversion==0x58 && pressure_rows[1]==1);

    /* If the command could have reached the sensor before a long stall, discard the pair. */
    conversion_delay=115;
    CHECK(ms_start());
    conversion_delay=0;
    CHECK(ms_poll() && conversion==0x58 && pressure_rows[1]==1);
    tick+=10; CHECK(ms_poll() && conversion==0x48);
    tick+=10; CHECK(ms_poll() && pressure_rows[1]==2);

    for (unsigned late_pressure=0;late_pressure<2;late_pressure++) {
        unsigned second=2+late_pressure, updates=pressure_updates;
        tick=1000*second;
        CHECK(ms_start());
        if (late_pressure) { tick+=10; CHECK(ms_poll() && conversion==0x48); }
        /* The read begins at 105 ms but completes after the 110 ms limit. */
        tick+=105; pressure_read_delay=15;
        CHECK(ms_poll() && conversion==0x58);
        CHECK(!pressure_rows[second] && pressure_updates==updates);
        pressure_read_delay=0;
        tick+=10; CHECK(ms_poll() && conversion==0x48);
        tick+=10; CHECK(ms_poll() && pressure_rows[second]==1 && pressure_updates==updates+1);
    }
    tick=4000;
    CHECK(ms_start());
    tick+=10; CHECK(ms_poll() && conversion==0x48);
    tick+=95; pressure_read_delay=15;
    CHECK(ms_poll() && pressure_rows[4]==1); /* Exact age limit remains valid. */
    puts("Pressure conversion timing, clock wrap and partial hub silence/recovery passed");
}
int main(int argc,char **argv) {
    if (argc>1 && !strcmp(argv[1],"boundaries")) { test_sensor_boundaries(); return 0; }
    if (argc>1 && !strcmp(argv[1],"flood")) {
        gnss_flood_test=true;
        if (!setjmp(finished)) ReadGnssTask(NULL);
        CHECK(flood_passes==4 && !fixes && attempts==1);
        puts("Continuously replenished GNSS input yields every 256 bytes");
        return 0;
    }
    environment=argc>1 && !strcmp(argv[1],"environment");
    if (!setjmp(finished)) {
        if (environment) ReadEnvironmentTask(NULL); else ReadGnssTask(NULL);
        CHECK(false);
    }
    if (environment) {
        CHECK(attempts==2 && prom_rows==2 && corrupt_prom_reads==1);
        CHECK(statuses[DEV_MS]==0 && statuses[DEV_BNO]==ATLAS_ERROR_IO);
        for (unsigned sec=0; sec<RUN_SECONDS; sec++) {
            /* Complete seconds inside each window avoid partial transition bins. */
            if ((sec>=5 && sec<14) || sec>=21) CHECK(pressure_rows[sec]==50);
            /* The simulated blocking hub startup also occupies the shared task. */
            if (sec<4 || (sec>=15 && sec<20)) CHECK(!pressure_rows[sec]);
            for (unsigned stream=0; stream<4; stream++) {
                if (sec>=15 && sec<26) CHECK(hub_rows[sec][stream]>=19 && hub_rows[sec][stream]<=20);
                if (sec<14 || sec>=26) CHECK(!hub_rows[sec][stream]);
            }
        }
    } else {
        CHECK(attempts==5 && sent_at[0]==0 && sent_at[1]>=5000 && sent_at[2]>=5400);
        CHECK(sent_at[3]-sent_at[2]>=5000 && statuses[DEV_GNSS]==0);
        CHECK(gnss_3d==2 && gnss_no_fix>50 && fixes==gnss_3d+gnss_no_fix);
        CHECK(fixes==forwarded && gnss_bad==2 && imu_edges==0);
        test_capture_age();
    }
    puts("sensor service recovery, acknowledgment and phase scheduling checks passed");
    return 0;
}
