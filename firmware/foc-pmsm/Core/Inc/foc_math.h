#ifndef FOC_MATH_H
#define FOC_MATH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Mathematical constants (single-precision float for Cortex-M4F FPU) */
#define FOC_PI          3.14159265358979323846f
#define FOC_TWO_PI      6.28318530717958647692f
#define FOC_INV_SQRT3   0.57735026918962576451f
#define FOC_SQRT3_OVER2 0.86602540378443864676f

typedef struct {
    float alpha;
    float beta;
} foc_ab_t;

typedef struct {
    float d;
    float q;
} foc_dq_t;

typedef struct {
    float a;
    float b;
    float c;
} foc_abc_t;

typedef struct {
    float kp;       /* Proportional gain */
    float ki_ts;    /* Integral gain * sample time (Ki * Ts) */
    float integ;    /* Integrator state */
} foc_pi_t;

typedef struct {
    float vdc;          /* DC bus voltage [V] */
    float vmax;         /* Linear SVPWM phase peak limit = Vdc / sqrt(3) [V] */
    float id_ref;       /* d-axis current reference [A] */
    float iq_ref;       /* Held q-axis current reference [A] */
    float imax;         /* Peak phase current limit [A] */
    uint32_t speed_div; /* Speed loop decimation ratio (e.g., 10 for 2 kHz / 20 kHz) */
    uint32_t tick;      /* PWM cycle counter */
    foc_pi_t pi_id;     /* d-axis current PI controller */
    foc_pi_t pi_iq;     /* q-axis current PI controller */
    foc_pi_t pi_speed;  /* Outer mechanical speed PI controller */
} foc_ctrl_t;

/* Core transforms */
foc_ab_t  foc_clarke(float ia, float ib);
foc_dq_t  foc_park(foc_ab_t ab, float sin_theta, float cos_theta);
foc_ab_t  foc_inv_park(foc_dq_t dq, float sin_theta, float cos_theta);

/* Discrete PI controller with dynamic clamping anti-windup */
void      foc_pi_init(foc_pi_t *pi, float kp, float ki, float ts);
void      foc_pi_reset(foc_pi_t *pi);
float     foc_pi_step(foc_pi_t *pi, float err, float u_min, float u_max);

/* Space-Vector PWM (min-max zero-sequence injection) */
foc_abc_t foc_svpwm(foc_ab_t v_ab, float vdc);

/* Full cascaded FOC step (runs at PWM rate) */
void      foc_ctrl_init(foc_ctrl_t *ctrl, float vdc, float imax,
                        float kp_i, float ki_i, float ts_i,
                        float kp_w, float ki_w, float ts_w,
                        uint32_t speed_div);
foc_abc_t foc_ctrl_step(foc_ctrl_t *ctrl, float w_ref, float w_meas,
                        float ia, float ib, float theta_e,
                        foc_dq_t *idq_out, foc_dq_t *vdq_out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H */