#include <math.h>
#include "pmsm_plant.h"

void pmsm_plant_init(pmsm_plant_t *plant, float vdc, float p, float rs,
                     float ls, float psif, float j, float b, float ts)
{
    plant->vdc     = vdc;
    plant->p       = p;
    plant->rs      = rs;
    plant->ls      = ls;
    plant->psif    = psif;
    plant->j       = j;
    plant->b       = b;
    plant->kt      = 1.5f * p * psif;
    plant->ts      = ts;
    plant->id      = 0.0f;
    plant->iq      = 0.0f;
    plant->wm      = 0.0f;
    plant->theta_e = 0.0f;
}

void pmsm_plant_step(pmsm_plant_t *plant, foc_abc_t duty, float load_torque)
{
    /* 1. Ideal 2-level inverter phase voltages */
    float vdc_3  = plant->vdc / 3.0f;
    float va_inv = vdc_3 * (2.0f * duty.a - duty.b - duty.c);
    float vb_inv = vdc_3 * (2.0f * duty.b - duty.a - duty.c);

    /* 2. Stationary alpha-beta to rotating d-q voltages */
    float valpha = va_inv;
    float vbeta  = (va_inv + 2.0f * vb_inv) * FOC_INV_SQRT3;
    float s = sinf(plant->theta_e);
    float c = cosf(plant->theta_e);
    float vd =  valpha * c + vbeta * s;
    float vq = -valpha * s + vbeta * c;

    /* 3. Forward Euler stator current and rotor mechanical updates */
    float we      = plant->p * plant->wm;
    float inv_ls  = 1.0f / plant->ls;
    float id_curr = plant->id;
    float iq_curr = plant->iq;

    float did = (vd - plant->rs * id_curr + we * plant->ls * iq_curr) * inv_ls;
    float diq = (vq - plant->rs * iq_curr - we * (plant->ls * id_curr + plant->psif)) * inv_ls;

    plant->id = id_curr + plant->ts * did;
    plant->iq = iq_curr + plant->ts * diq;

    float te  = plant->kt * plant->iq;
    float dwm = (te - load_torque - plant->b * plant->wm) / plant->j;
    plant->wm += plant->ts * dwm;

    plant->theta_e = fmodf(plant->theta_e + plant->ts * we, FOC_TWO_PI);
    if (plant->theta_e < 0.0f) {
        plant->theta_e += FOC_TWO_PI;
    }
}

void pmsm_plant_phase_currents(const pmsm_plant_t *plant, float *ia, float *ib)
{
    float s = sinf(plant->theta_e);
    float c = cosf(plant->theta_e);
    float ialpha = plant->id * c - plant->iq * s;
    float ibeta  = plant->id * s + plant->iq * c;

    *ia = ialpha;
    *ib = -0.5f * ialpha + FOC_SQRT3_OVER2 * ibeta;
}