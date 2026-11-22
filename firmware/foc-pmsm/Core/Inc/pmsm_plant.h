#ifndef PMSM_PLANT_H
#define PMSM_PLANT_H

#include "foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float vdc;      /* DC bus voltage [V] */
    float p;        /* Pole pairs [-] */
    float rs;       /* Stator phase resistance [Ohm] */
    float ls;       /* Stator inductance Ld = Lq [H] */
    float psif;     /* Permanent magnet flux linkage [Wb] */
    float j;        /* Rotor inertia [kg*m^2] */
    float b;        /* Viscous friction [N*m*s/rad] */
    float kt;       /* Torque constant = 1.5 * p * psif [N*m/A] */
    float ts;       /* Integration step time [s] */

    /* Dynamic states */
    float id;       /* d-axis stator current [A] */
    float iq;       /* q-axis stator current [A] */
    float wm;       /* Mechanical rotor speed [rad/s] */
    float theta_e;  /* Electrical rotor angle [0, 2*pi) [rad] */
} pmsm_plant_t;

void pmsm_plant_init(pmsm_plant_t *plant, float vdc, float p, float rs,
                     float ls, float psif, float j, float b, float ts);
void pmsm_plant_step(pmsm_plant_t *plant, foc_abc_t duty, float load_torque);
void pmsm_plant_phase_currents(const pmsm_plant_t *plant, float *ia, float *ib);

#ifdef __cplusplus
}
#endif

#endif /* PMSM_PLANT_H */