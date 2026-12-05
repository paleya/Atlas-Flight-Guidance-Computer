#pragma once
#include "record.h"
#include "continuity.h"
typedef enum { PYRO_DISABLED, PYRO_APOGEE, PYRO_ALTITUDE, PYRO_MANUAL } PyroMode;
typedef enum { PYRO_IDLE, PYRO_PENDING, PYRO_PULSING, PYRO_WAITING, PYRO_DONE, PYRO_NO_CONTINUITY, PYRO_CANCELED } PyroStage;
typedef struct {
    PyroMode mode; PyroStage stage;
    int32_t altitude_mm;
    uint32_t started_ms,finished_ms;
    uint8_t attempts;
    bool triggered, above, manual;
} PyroChannel;
typedef struct { PyroChannel channel[5]; bool armed; } PyroController;
typedef struct {
    uint32_t now_ms,sample_ms;
    Phase phase;
    int32_t altitude_mm;
    uint8_t continuity[5];
    bool supply_present,hardware_busy,hardware_fault,apogee_seen,altitude_valid;
} PyroInput;
typedef struct { uint8_t start_mask; bool stop; } PyroAction;
bool pyro_configure(PyroController *p,unsigned channel,PyroMode mode,int32_t altitude_mm,Phase phase);
bool pyro_arm(PyroController *p,const PyroInput *in);
void pyro_disarm(PyroController *p);
bool pyro_manual(PyroController *p,unsigned channel,const PyroInput *in);
PyroAction pyro_step(PyroController *p,const PyroInput *in);
