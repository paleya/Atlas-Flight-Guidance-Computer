#pragma once
#include "roll.h"

typedef struct {
    bool have_pad_msl;
    float pad_msl_m;
} FinCfd;
void cfd_defaults(FinCfd *model);
typedef enum { CFD_FX, CFD_FY, CFD_FZ, CFD_MX, CFD_MY, CFD_MZ } CfdComponent;
bool cfd_coefficients(CfdComponent component,float speed_m_s,float altitude_msl_m,float c[5]);
/* Raw six-component source comparison; this is not a control API. */
bool cfd_loads(float deflection_rad,float speed_m_s,float altitude_msl_m,float force_cad[3],float moment_cad[3]);
/* Raw source diagnostics only: old CAD Y is the new body's roll X.
 * c[i] multiplies d^i, d in degrees. These diagnostic evaluators do not certify
 * extrapolation. All control must use the shared mirrored inverse below. */
bool cfd_my_coefficients(float speed_m_s, float altitude_msl_m, float c[5]);
float cfd_polynomial(const float c[5], float degrees);
/* Bounded, deterministic inverse of a strictly monotonic quartic on [lo,hi].
 * Checks derivative extrema analytically, then 24 bisection iterations. */
RollModelResult cfd_inverse_polynomial(const float c[5], float moment_nm,
                                      float lo_deg, float hi_deg, float *degrees);
RollModelResult cfd_roll_inverse(void *context, float moment_nm, float altitude_agl_m,
                                float speed_m_s, float *fin_rad);
/* Shared flight/HIL control model: |P(d)-P(0)| on d=0..30 degrees,
 * odd symmetry for negative demand: f(-M)=-f(M), f(0)=0.
 * Uses only the positive-deflection fit; never evaluates it at negative d.
 * Altitude is MSL; cfd_roll_inverse converts flight AGL using the pad origin.
 * Accepted envelope: 50..320 m/s, 100..1400 m MSL, monotonic branch only. */
RollModelResult cfd_roll_inverse_msl(void *unused,float moment_nm,float altitude_msl_m,
                                   float speed_m_s,float *fin_rad);
