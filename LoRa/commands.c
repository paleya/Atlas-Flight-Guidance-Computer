#include "commands.h"
#include "camera.h"
#include "record.h"
#include <stddef.h>
#include <string.h>

static bool number(const char **p, uint64_t limit, uint64_t *out) {
    uint64_t n = 0;
    const char *s = *p;
    if (*s < '0' || *s > '9') {
        return false;
    }
    do {
        unsigned d = (unsigned)(*s++ - '0');
        if (d > limit || n > (limit - d) / 10) {
            return false;
        }
        n = n * 10 + d;
    } while (*s >= '0' && *s <= '9');
    *out = n;
    *p = s;
    return true;
}
static bool signed_number(const char **p, uint64_t limit, int32_t *out) {
    bool negative = **p == '-';
    if (negative) (*p)++;
    uint64_t n;
    if (!number(p, limit, &n)) return false;
    *out = negative ? -(int32_t)n : (int32_t)n;
    return true;
}
bool command_parse(const char *p, Command *out) {
    uint64_t id, value = 0, duration = 0;
    int32_t args[6]={0};
    if (strncmp(p, "C1,", 3)) {
        return false;
    }
    p += 3;
    if (!number(&p, 2147483647, &id) || !id || *p++ != ',') {
        return false;
    }
    Action action;
    if (!strcmp(p,"HIL_STOP")) action=CMD_HIL_STOP;
    else if (!strncmp(p,"HIL_START,",10)) {
        action=CMD_HIL_START; p+=10; uint64_t n;
        if (!number(&p,320000,&value) || *p++!=',') return false;
        if (!number(&p,2200000,&n) || *p++!=',') return false;
        args[0]=(int32_t)n;
        if (!number(&p,30000,&n) || !n || *p++!=',') return false;
        args[1]=(int32_t)n;
        for (unsigned i=0;i<4;i++) {
            bool negative=*p=='-'; if (negative) p++;
            if (!number(&p,1,&n) || n!=1 || (i<3 ? *p++!=',' : *p!='\0')) return false;
            args[i+2]=negative ? -1 : 1;
        }
    } else if (!strncmp(p,"HIL_SET,",8)) {
        action=CMD_HIL_SET; p+=8; uint64_t n;
        if (!number(&p,2147483647,&value) || !value || *p++!=',') return false;
        if (!number(&p,320000,&n) || *p++!=',') return false;
        args[0]=(int32_t)n;
        if (!number(&p,2200000,&n) || *p) return false;
        args[1]=(int32_t)n;
    } else if (!strncmp(p,"HIL_SCENARIO,",13)) {
        action=CMD_HIL_SCENARIO; p+=13; uint64_t n; int32_t s32;
        if (!number(&p,2147483647,&value) || !value || *p++!=',') return false;
        if (!number(&p,1,&n) || *p++!=',') return false;
        args[0]=(int32_t)n;
        if (!number(&p,4,&n) || *p++!=',') return false;
        args[1]=(int32_t)n;
        if (!number(&p,3,&n) || *p++!=',') return false;
        args[2]=(int32_t)n;
        if (!signed_number(&p,90000,&args[3]) || *p++!=',') return false;
        if (!number(&p,120000,&n) || *p++!=',') return false;
        args[4]=(int32_t)n;
        if ((args[2]==1 || args[2]==3) && args[4]<1000) return false;
        if (!number(&p,180000,&n) || *p++!=',') return false;
        if (args[2]==2 && n<500) return false;
        if (!signed_number(&p,90000,&s32) || *p) return false;
        args[5] = args[2]==2 ? (int32_t)n : s32;
    } else if (!strncmp(p,"HIL_REF,",8) || !strncmp(p,"HIL_PING,",9)) {
        bool reference=p[4]=='R'; action=reference ? CMD_HIL_REFERENCE : CMD_HIL_KEEPALIVE;
        p+=reference ? 8 : 9;
        if (!number(&p,2147483647,&value) || !value || *p) return false;
    } else if (!strcmp(p,"PYRO_ARM")) action=CMD_PYRO_ARM;
    else if (!strcmp(p,"PYRO_DISARM")) action=CMD_PYRO_DISARM;
    else if (!strncmp(p,"PYRO_FIRE,",10)) {
        action=CMD_PYRO_FIRE; p+=10;
        if (!number(&p,5,&value) || value<1 || *p) return false;
    } else if (!strncmp(p,"PYRO_CFG,",9)) {
        action=CMD_PYRO_CONFIG; p+=9; uint64_t mode,altitude;
        if (!number(&p,5,&value) || value<1 || *p++!=',' || !number(&p,3,&mode) || *p++!=',' ||
            !number(&p,2200000,&altitude) || *p) return false;
        args[0]=(int32_t)mode; args[1]=(int32_t)altitude;
    } else if (!strncmp(p,"SERVO,",6)) {
        action=CMD_SERVO; p+=6; uint64_t angle;
        if (!number(&p,6,&value) || value<3 || *p++!=',') return false;
        bool negative=*p=='-'; if (negative) p++;
        if (!number(&p,30000,&angle) || *p++!=',' || !number(&p,2000,&duration) || !duration || *p) return false;
        args[0]=negative ? -(int32_t)angle : (int32_t)angle;
    } else if (!strncmp(p,"INITIAL,",8)) {
        action=CMD_INITIAL; p+=8;
        for (unsigned i=0;i<6;i++) {
            uint64_t n; bool negative=*p=='-'; if (negative) p++;
            if (!number(&p,i<3 ? 100000000u : 500000u,&n) || (i<5 ? *p++!=',' : *p!='\0')) return false;
            args[i]=negative ? -(int32_t)n : (int32_t)n;
        }
    } else if (!strcmp(p, "PAD")) {
        action = CMD_PAD;
    } else if (!strcmp(p, "ZERO")) {
        action = CMD_ZERO;
    } else if (!strncmp(p, "SENSOR_CHECK,", 13)) {
        action = CMD_SENSOR_CHECK;
        p += 13;
        if (!number(&p, DEV_ADC, &value) || value < DEV_LSM || *p) return false;
    } else if (!strcmp(p, "SETUP")) {
        action = CMD_SETUP;
    } else if (!strcmp(p, "PING")) {
        action = CMD_PING;
    } else if (!strcmp(p, "FLIGHT_SIM")) {
        action = CMD_FLIGHT_SIM;
    } else if (!strcmp(p, "RECOVER")) {
        action = CMD_RECOVER;
    } else if (!strncmp(p, "CAM,", 4)) {
        action = CMD_CAMERA;
        p += 4;
        if (!strcmp(p, "START")) value = CAM_START;
        else if (!strcmp(p, "STOP")) value = CAM_STOP;
        else if (!strcmp(p, "CONFIRM_STANDBY")) value = CAM_CONFIRM_STANDBY;
        else if (!strcmp(p, "CONFIRM_RECORDING")) value = CAM_CONFIRM_RECORDING;
        else return false;
    } else if (!strncmp(p, "TIME,", 5)) {
        action = CMD_TIME;
        p += 5;
        if (!number(&p, 4102444799999ULL, &value) || *p || value < 1577836800000ULL) {
            return false;
        }
    } else if (!strncmp(p, "REF,", 4)) {
        action = CMD_REFERENCE;
        p += 4;
        if (!number(&p, 120000, &value) || *p || value < 10000) {
            return false;
        }
    } else if (!strncmp(p, "BEEP,", 5)) {
        action = CMD_BEEP;
        p += 5;
        if (!number(&p, 10000, &value) || value < 300 || *p++ != ',' ||
            !number(&p, 2000, &duration) || !duration || *p) {
            return false;
        }
    } else {
        return false;
    }
    *out = (Command){
        .id = (uint32_t)id, .action = action, .value = value, .duration = (uint32_t)duration};
    memcpy(out->args,args,sizeof args);
    return true;
}
