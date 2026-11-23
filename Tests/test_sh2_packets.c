/* Exercise the shipped CEVA parser with real framed, truncated and hostile cargo. */
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"SH2 packet line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
static uint8_t wire[SH2_HAL_MAX_TRANSFER_IN], next_sequence[8];
static unsigned wire_length, samples, errors, features;
static uint32_t now;
static sh2_SensorEvent_t last;
static int hal_open(sh2_Hal_t *hal) { (void)hal; return SH2_OK; }
static void hal_close(sh2_Hal_t *hal) { (void)hal; }
static int hal_read(sh2_Hal_t *hal,uint8_t *out,unsigned capacity,uint32_t *stamp) {
    (void)hal; CHECK(wire_length<=capacity); *stamp=now;
    memcpy(out,wire,wire_length); unsigned n=wire_length; wire_length=0; return (int)n;
}
static int hal_write(sh2_Hal_t *hal,uint8_t *bytes,unsigned n) { (void)hal; (void)bytes; return (int)n; }
static uint32_t hal_time(sh2_Hal_t *hal) { (void)hal; now+=1000; return now; }
static void event(void *context,sh2_AsyncEvent_t *e) {
    (void)context;
    if (e->eventId==SH2_SHTP_EVENT) errors++;
    if (e->eventId==SH2_GET_FEATURE_RESP) features++;
}
static void sample(void *context,sh2_SensorEvent_t *s) { (void)context; samples++; last=*s; }
static void queue(uint8_t channel,const uint8_t *data,unsigned n,bool continuation) {
    CHECK(n+4<=sizeof wire);
    wire[0]=(uint8_t)(n+4); wire[1]=(uint8_t)(((n+4)>>8)|(continuation?0x80:0));
    wire[2]=channel; wire[3]=channel<8 ? next_sequence[channel]++ : 0;
    memcpy(wire+4,data,n); wire_length=n+4;
}
static void feed(uint8_t channel,const uint8_t *data,unsigned n,bool continuation) {
    queue(channel,data,n,continuation); sh2_service();
}
int main(void) {
    sh2_Hal_t hal={.open=hal_open,.close=hal_close,.read=hal_read,.write=hal_write,.getTimeUs=hal_time};
    const uint8_t reset[]={1}; queue(1,reset,sizeof reset,false);
    CHECK(sh2_open(&hal,event,NULL)==SH2_OK && sh2_setSensorCallback(sample,NULL)==SH2_OK);
    uint8_t report[60]={SH2_RAW_ACCELEROMETER,0,3};
    for (unsigned length=1;length<16;length++) {
        unsigned before=errors; feed(3,report,length,false);
        CHECK(!samples && errors==before+1);
    }
    feed(3,report,16,false); CHECK(samples==1 && last.len==16);
    /* Valid bytes left in the buffer must never complete the next short report. */
    feed(3,report,4,false); CHECK(samples==1);
    for (unsigned channel=8;channel<=255;channel++) {
        unsigned before=errors; feed((uint8_t)channel,report,16,false);
        CHECK(samples==1 && errors==before+1);
    }
    feed(3,report,16,true); CHECK(samples==1); /* orphan continuation */
    /* First header-only read followed by the full continuation, as on Atlas I2C. */
    queue(3,report,16,false); wire_length=4; sh2_service(); CHECK(samples==1);
    feed(3,report,16,true); CHECK(samples==2 && last.report[0]==SH2_RAW_ACCELEROMETER);
    /* Interrupted assembly cannot be replaced by a mismatched continuation. */
    queue(3,report,16,false); wire_length=8; sh2_service();
    feed(3,report,16,true); CHECK(samples==2);
    feed(3,report,16,false); CHECK(samples==3);
    /* Reject complete bad-sequence packets before invoking any sensor callback. */
    unsigned before=errors;
    queue(3,report,16,false); wire[3]++; next_sequence[3]++; sh2_service();
    CHECK(samples==3 && errors==before+1);
    feed(3,report,16,false); CHECK(samples==4);
    report[0]=0xfc; /* Get Feature response, 17 bytes. */
    for (unsigned length=1;length<17;length++) {
        unsigned before=errors; feed(2,report,length,false);
        CHECK(!features && errors==before+1);
    }
    feed(2,report,17,false); CHECK(features==1);
    before=errors;
    queue(2,report,17,false); wire[3]++; next_sequence[2]++; sh2_service();
    CHECK(features==1 && errors==before+1);
    for (unsigned length=1;length<14;length++) {
        unsigned before=errors; feed(5,report,length,false);
        CHECK(samples==4 && errors==before+1);
    }
    feed(5,report,14,false); CHECK(samples==5 && last.delay_uS==0);
    /* Extreme signed timestamp rebases must not overflow signed arithmetic. */
    uint8_t timed[26]={0xfb};
    write32(timed+1,INT32_MIN); timed[5]=0xfa; write32(timed+6,INT32_MAX);
    timed[10]=SH2_RAW_ACCELEROMETER;
    feed(3,timed,sizeof timed,false);
    CHECK(samples==6 && last.delay_uS==INT64_C(4294967295)*100);
    const uint8_t sign[]={0xff,0xff,0xff,0xff};
    CHECK(readu32(sign)==UINT32_MAX && read32(sign)==-1);
    sh2_close();
    puts("SH2 truncated reports, channels, continuations, recovery and extreme timestamps passed");
    return 0;
}
