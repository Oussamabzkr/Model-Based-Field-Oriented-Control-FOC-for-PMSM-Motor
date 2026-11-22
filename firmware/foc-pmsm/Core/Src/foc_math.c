#include <math.h>
#include "foc_math.h"

static float clampf(float x, float lo, float hi)
{
    if (x > hi) {
        return hi;
    }
    if (x < lo) {
        return lo;
    }
    return x;
}

foc_ab_t foc_clarke(float ia, float ib)
{
    foc_ab_t out;
    out.alpha = ia;
    out.beta  = (ia + 2.0f * ib) * FOC_INV_SQRT3;
    return out;
}

foc_dq_t foc_park(foc_ab_t ab, float sin_theta, float cos_theta)
{
    foc_dq_t out;
    out.d =  ab.alpha * cos_theta + ab.beta * sin_theta;
    out.q = -ab.alpha * sin_theta + ab.beta * cos_theta;
    return out;
}

foc_ab_t foc_inv_park(foc_dq_t dq, float sin_theta, float cos_theta)
{
    foc_ab_t out;
    out.alpha = dq.d * cos_theta - dq.q * sin_theta;
    out.beta  = dq.d * sin_theta + dq.q * cos_theta;
    return out;
}

void foc_pi_init(foc_pi_t *pi, float kp, float ki, float ts)
{
    pi->kp    = kp;
    pi->ki_ts = ki * ts;
    pi->integ = 0.0f;
}

void foc_pi_reset(foc_pi_t *pi)
{
    pi->integ = 0.0f;
}

float foc_pi_step(foc_pi_t *pi, float err, float u_min, float u_max)
{
    float p_term  = pi->kp * err;
    float i_cand  = pi->integ + pi->ki_ts * err;
    float u_unsat = p_term + i_cand;
    float u_sat   = clampf(u_unsat, u_min, u_max);

    /* Conditional integration: update state if unsaturated OR error unwinds saturation */
    if ((u_unsat == u_sat) || ((u_unsat - u_sat) * err < 0.0f)) {
        pi->integ = i_cand;
    }
    return u_sat;
}

foc_abc_t foc_svpwm(foc_ab_t v_ab, float vdc)
{
    foc_abc_t duty;
    float va = v_ab.alpha;
    float vb = -0.5f * v_ab.alpha + FOC_SQRT3_OVER2 * v_ab.beta;
    float vc = -0.5f * v_ab.alpha - FOC_SQRT3_OVER2 * v_ab.beta;

    float vmin = va;
    if (vb < vmin) { vmin = vb; }
    if (vc < vmin) { vmin = vc; }

    float vmax = va;
    if (vb > vmax) { vmax = vb; }
    if (vc > vmax) { vmax = vc; }

    float v0 = -0.5f * (vmin + vmax);
    float inv_vdc = 1.0f / vdc;

    duty.a = clampf(0.5f + (va + v0) * inv_vdc, 0.0f, 1.0f);
    duty.b = clampf(0.5f + (vb + v0) * inv_vdc, 0.0f, 1.0f);
    duty.c = clampf(0.5f + (vc + v0) * inv_vdc, 0.0f, 1.0f);
    return duty;
}

void foc_ctrl_init(foc_ctrl_t *ctrl, float vdc, float imax,
                   float kp_i, float ki_i, float ts_i,
                   float kp_w, float ki_w, float ts_w,
                   uint32_t speed_div)
{
    ctrl->vdc       = vdc;
    ctrl->vmax      = vdc * FOC_INV_SQRT3;
    ctrl->id_ref    = 0.0f;
    ctrl->iq_ref    = 0.0f;
    ctrl->imax      = imax;
    ctrl->speed_div = (speed_div > 0U) ? speed_div : 1U;
    ctrl->tick      = 0U;

    foc_pi_init(&ctrl->pi_id, kp_i, ki_i, ts_i);
    foc_pi_init(&ctrl->pi_iq, kp_i, ki_i, ts_i);
    foc_pi_init(&ctrl->pi_speed, kp_w, ki_w, ts_w);
}

foc_abc_t foc_ctrl_step(foc_ctrl_t *ctrl, float w_ref, float w_meas,
                        float ia, float ib, float theta_e,
                        foc_dq_t *idq_out, foc_dq_t *vdq_out)
{
    /* 1. Outer speed loop (decimated by speed_div) */
    if ((ctrl->tick % ctrl->speed_div) == 0U) {
        ctrl->iq_ref = foc_pi_step(&ctrl->pi_speed, w_ref - w_meas,
                                   -ctrl->imax, ctrl->imax);
    }
    ctrl->tick++;

    /* 2. Clarke & Park transforms */
    float s = sinf(theta_e);
    float c = cosf(theta_e);
    foc_ab_t i_ab  = foc_clarke(ia, ib);
    foc_dq_t i_dq  = foc_park(i_ab, s, c);

    /* 3. Inner d-q current loops with voltage circle limit */
    float vd_lim = 0.9f * ctrl->vmax;
    float vd = foc_pi_step(&ctrl->pi_id, ctrl->id_ref - i_dq.d, -vd_lim, vd_lim);

    float vq_sq  = (ctrl->vmax * ctrl->vmax) - (vd * vd);
    float vq_lim = (vq_sq > 0.0f) ? sqrtf(vq_sq) : 0.0f;
    float vq = foc_pi_step(&ctrl->pi_iq, ctrl->iq_ref - i_dq.q, -vq_lim, vq_lim);

    /* 4. Inverse Park & SVPWM */
    foc_dq_t v_dq  = { vd, vq };
    foc_ab_t v_ab  = foc_inv_park(v_dq, s, c);
    foc_abc_t duty = foc_svpwm(v_ab, ctrl->vdc);

    if (idq_out != 0) {
        *idq_out = i_dq;
    }
    if (vdq_out != 0) {
        *vdq_out = v_dq;
    }
    return duty;
}