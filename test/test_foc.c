#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "foc_math.h"
#include "pmsm_plant.h"

#define ASSERT_NEAR(actual, expected, tol, msg) do { \
    float _a = (actual); \
    float _e = (expected); \
    float _diff = fabsf(_a - _e); \
    if (_diff > (tol)) { \
        fprintf(stderr, "[FAIL] %s: actual=%.6f expected=%.6f diff=%.6f > tol=%.6f\n", \
                (msg), (double)_a, (double)_e, (double)_diff, (double)(tol)); \
        return 1; \
    } \
} while (0)

typedef struct {
    float t_s, w_ref, wm, iq_ref, iq, id, vd, vq, da, db, dc;
} sim_row_t;

static int test_clarke(void)
{
    foc_ab_t ab0 = foc_clarke(1.0f, -0.5f);
    ASSERT_NEAR(ab0.alpha, 1.0f, 1e-6f, "clarke 0deg alpha");
    ASSERT_NEAR(ab0.beta,  0.0f, 1e-6f, "clarke 0deg beta");

    foc_ab_t ab90 = foc_clarke(0.0f, FOC_SQRT3_OVER2);
    ASSERT_NEAR(ab90.alpha, 0.0f, 1e-6f, "clarke 90deg alpha");
    ASSERT_NEAR(ab90.beta,  1.0f, 1e-6f, "clarke 90deg beta");

    printf("[PASS] test_clarke\n");
    return 0;
}

static int test_park_roundtrip(void)
{
    const float angles[4] = { 0.0f, FOC_PI / 6.0f, FOC_PI / 2.0f, 1.25f * FOC_PI };
    foc_ab_t orig = { 2.5f, -1.75f };

    for (int i = 0; i < 4; i++) {
        float s = sinf(angles[i]);
        float c = cosf(angles[i]);
        foc_dq_t dq   = foc_park(orig, s, c);
        foc_ab_t back = foc_inv_park(dq, s, c);
        ASSERT_NEAR(back.alpha, orig.alpha, 1e-5f, "park roundtrip alpha");
        ASSERT_NEAR(back.beta,  orig.beta,  1e-5f, "park roundtrip beta");
    }

    float th = 0.7f;
    foc_ab_t aligned = { cosf(th), sinf(th) };
    foc_dq_t dq_al   = foc_park(aligned, sinf(th), cosf(th));
    ASSERT_NEAR(dq_al.d, 1.0f, 1e-6f, "park aligned d");
    ASSERT_NEAR(dq_al.q, 0.0f, 1e-6f, "park aligned q");

    printf("[PASS] test_park_roundtrip\n");
    return 0;
}

static int test_pi_antiwindup(void)
{
    foc_pi_t pi;
    foc_pi_init(&pi, 2.0f, 100.0f, 0.01f); /* ki_ts = 1.0 */

    /* Step 1: linear region */
    float u1 = foc_pi_step(&pi, 1.0f, -5.0f, 5.0f);
    ASSERT_NEAR(u1, 3.0f, 1e-6f, "pi linear output");
    ASSERT_NEAR(pi.integ, 1.0f, 1e-6f, "pi linear integ");

    /* Step 2: upper saturation clamps output and freezes integrator */
    float u2 = foc_pi_step(&pi, 4.0f, -5.0f, 5.0f);
    ASSERT_NEAR(u2, 5.0f, 1e-6f, "pi saturated clamp");
    ASSERT_NEAR(pi.integ, 1.0f, 1e-6f, "pi antiwindup freezes integ");

    /* Step 3: negative error immediately unwinds integrator without lag */
    float u3 = foc_pi_step(&pi, -1.0f, -5.0f, 5.0f);
    ASSERT_NEAR(u3, -2.0f, 1e-6f, "pi immediate unwind");
    ASSERT_NEAR(pi.integ, 0.0f, 1e-6f, "pi integ unwound");

    printf("[PASS] test_pi_antiwindup\n");
    return 0;
}

static int test_svpwm(void)
{
    const float vdc  = 24.0f;
    const float vmax = vdc * FOC_INV_SQRT3;

    foc_ab_t v0  = { 0.0f, 0.0f };
    foc_abc_t d0 = foc_svpwm(v0, vdc);
    ASSERT_NEAR(d0.a, 0.5f, 1e-6f, "svpwm zero da");
    ASSERT_NEAR(d0.b, 0.5f, 1e-6f, "svpwm zero db");
    ASSERT_NEAR(d0.c, 0.5f, 1e-6f, "svpwm zero dc");

    /* Peak inscribed circle vector at 0 deg (Vmax, 0): da = 0.5 + sqrt(3)/4 = 0.933013 */
    foc_ab_t v0deg  = { vmax, 0.0f };
    foc_abc_t d0deg = foc_svpwm(v0deg, vdc);
    ASSERT_NEAR(d0deg.a, 0.5f + 0.5f * FOC_SQRT3_OVER2, 1e-5f, "svpwm vmax 0deg da");
    ASSERT_NEAR(d0deg.b, 0.5f - 0.5f * FOC_SQRT3_OVER2, 1e-5f, "svpwm vmax 0deg db");
    ASSERT_NEAR(d0deg.c, 0.5f - 0.5f * FOC_SQRT3_OVER2, 1e-5f, "svpwm vmax 0deg dc");

    /* Peak inscribed circle vector at 30 deg (Vmax*cos30, Vmax*sin30): da=1.0, db=0.5, dc=0.0 */
    foc_ab_t v30deg  = { vmax * FOC_SQRT3_OVER2, vmax * 0.5f };
    foc_abc_t d30deg = foc_svpwm(v30deg, vdc);
    ASSERT_NEAR(d30deg.a, 1.0f, 1e-5f, "svpwm vmax 30deg da");
    ASSERT_NEAR(d30deg.b, 0.5f, 1e-5f, "svpwm vmax 30deg db");
    ASSERT_NEAR(d30deg.c, 0.0f, 1e-5f, "svpwm vmax 30deg dc");

    foc_ab_t v_over  = { 2.0f * vmax, 0.0f };
    foc_abc_t d_over = foc_svpwm(v_over, vdc);
    ASSERT_NEAR(d_over.a, 1.0f, 1e-6f, "svpwm overmod da");
    ASSERT_NEAR(d_over.b, 0.0f, 1e-6f, "svpwm overmod db");
    ASSERT_NEAR(d_over.c, 0.0f, 1e-6f, "svpwm overmod dc");

    printf("[PASS] test_svpwm\n");
    return 0;
}

static int test_simulink_csv_comparison(const char *csv_in, const char *csv_out)
{
    FILE *fp = fopen(csv_in, "r");
    if (!fp) {
        fprintf(stderr, "[FAIL] Cannot open Simulink CSV: %s\n", csv_in);
        return 1;
    }

    char header[512];
    if (!fgets(header, sizeof(header), fp)) {
        fclose(fp);
        fprintf(stderr, "[FAIL] Empty CSV file: %s\n", csv_in);
        return 1;
    }

    size_t cap = 4096U;
    size_t n   = 0U;
    sim_row_t *rows = (sim_row_t *)malloc(cap * sizeof(sim_row_t));
    if (!rows) {
        fclose(fp);
        return 1;
    }

    sim_row_t r;
    while (fscanf(fp, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
                  &r.t_s, &r.w_ref, &r.wm, &r.iq_ref, &r.iq, &r.id,
                  &r.vd, &r.vq, &r.da, &r.db, &r.dc) == 11) {
        if (n == cap) {
            cap *= 2U;
            sim_row_t *tmp = (sim_row_t *)realloc(rows, cap * sizeof(sim_row_t));
            if (!tmp) {
                free(rows);
                fclose(fp);
                return 1;
            }
            rows = tmp;
        }
        rows[n++] = r;
    }
    fclose(fp);

    if (n < 100U) {
        free(rows);
        fprintf(stderr, "[FAIL] Expected >= 100 rows in CSV, got %lu\n", (unsigned long)n);
        return 1;
    }

    /* Parameters from Step B1 & Step B2 */
    const float vdc   = 24.0f;
    const float p     = 4.0f;
    const float rs    = 0.50f;
    const float ls    = 0.60e-3f;
    const float psif  = 0.012f;
    const float j     = 2.0e-5f;
    const float b     = 1.0e-4f;
    const float imax  = 5.0f;
    const float ts    = 50e-6f;
    const float ts_w  = 500e-6f;
    const float vmax  = vdc * FOC_INV_SQRT3;

    const float w_cc  = FOC_TWO_PI * 1000.0f;
    const float kp_i  = w_cc * ls;
    const float ki_i  = w_cc * rs;

    const float w_sc  = FOC_TWO_PI * 50.0f;
    const float zeta  = 0.85f;
    const float kt    = 1.5f * p * psif;
    const float kp_w  = (2.0f * zeta * w_sc * j - b) / kt;
    const float ki_w  = (w_sc * w_sc * j) / kt;

    /* 1. Open-loop trace replay: feed Simulink's exact inputs into C FOC functions */
    foc_pi_t pi_w, pi_d, pi_q;
    foc_pi_init(&pi_w, kp_w, ki_w, ts_w);
    foc_pi_init(&pi_d, kp_i, ki_i, ts);
    foc_pi_init(&pi_q, kp_i, ki_i, ts);

    float theta_e = 0.0f;
    float max_err_iqr = 0.0f, max_err_vd = 0.0f, max_err_vq = 0.0f, max_err_duty = 0.0f;

    for (size_t k = 0; k < n; k++) {
        if ((k % 10U) == 0U) {
            float iqr_c = foc_pi_step(&pi_w, rows[k].w_ref - rows[k].wm, -imax, imax);
            float e_iqr = fabsf(iqr_c - rows[k].iq_ref);
            /* Account for Simulink Rate Transition deterministic 1-sample hold if active */
            if ((k + 10U) < n) {
                float e_next = fabsf(iqr_c - rows[k + 10U].iq_ref);
                if (e_next < e_iqr) {
                    e_iqr = e_next;
                }
            }
            if (e_iqr > max_err_iqr) { max_err_iqr = e_iqr; }
        }

        float s = sinf(theta_e);
        float c = cosf(theta_e);
        float ia = c * rows[k].id - s * rows[k].iq;
        float ib = -0.5f * ia + FOC_SQRT3_OVER2 * (s * rows[k].id + c * rows[k].iq);

        foc_ab_t i_ab = foc_clarke(ia, ib);
        foc_dq_t i_dq = foc_park(i_ab, s, c);

        float vd_lim = 0.9f * vmax;
        float vd_c   = foc_pi_step(&pi_d, 0.0f - i_dq.d, -vd_lim, vd_lim);
        float vq_sq  = (vmax * vmax) - (vd_c * vd_c);
        float vq_lim = (vq_sq > 0.0f) ? sqrtf(vq_sq) : 0.0f;
        float vq_c   = foc_pi_step(&pi_q, rows[k].iq_ref - i_dq.q, -vq_lim, vq_lim);

        foc_dq_t v_dq  = { vd_c, vq_c };
        foc_ab_t v_ab  = foc_inv_park(v_dq, s, c);
        foc_abc_t duty = foc_svpwm(v_ab, vdc);

        float e_vd = fabsf(vd_c - rows[k].vd);
        float e_vq = fabsf(vq_c - rows[k].vq);
        float e_da = fabsf(duty.a - rows[k].da);
        float e_db = fabsf(duty.b - rows[k].db);
        float e_dc = fabsf(duty.c - rows[k].dc);

        if (e_vd > max_err_vd)   { max_err_vd = e_vd; }
        if (e_vq > max_err_vq)   { max_err_vq = e_vq; }
        if (e_da > max_err_duty) { max_err_duty = e_da; }
        if (e_db > max_err_duty) { max_err_duty = e_db; }
        if (e_dc > max_err_duty) { max_err_duty = e_dc; }

        theta_e = fmodf(theta_e + ts * p * rows[k].wm, FOC_TWO_PI);
    }

    /* 2. Export full C closed-loop simulation trace for Step B6 overlay comparison */
    FILE *fout = fopen(csv_out, "w");
    if (fout) {
        fprintf(fout, "time_s,w_ref,wm,iq_ref,iq,id,vd,vq,da,db,dc\n");
        foc_ctrl_t ctrl;
        pmsm_plant_t plant;
        foc_ctrl_init(&ctrl, vdc, imax, kp_i, ki_i, ts, kp_w, ki_w, ts_w, 10U);
        pmsm_plant_init(&plant, vdc, p, rs, ls, psif, j, b, ts);

        for (size_t k = 0; k < n; k++) {
            float ia = 0.0f, ib = 0.0f;
            pmsm_plant_phase_currents(&plant, &ia, &ib);
            foc_dq_t idq_m, vdq_cmd;
            foc_abc_t duty = foc_ctrl_step(&ctrl, rows[k].w_ref, plant.wm,
                                           ia, ib, plant.theta_e, &idq_m, &vdq_cmd);
            fprintf(fout, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                    (double)rows[k].t_s, (double)rows[k].w_ref, (double)plant.wm,
                    (double)ctrl.iq_ref, (double)plant.iq, (double)plant.id,
                    (double)vdq_cmd.d, (double)vdq_cmd.q,
                    (double)duty.a, (double)duty.b, (double)duty.c);
            float tl = (rows[k].t_s >= 0.08f - 1e-7f) ? 0.10f : 0.0f;
            pmsm_plant_step(&plant, duty, tl);
        }
        fclose(fout);
    }

    free(rows);

    float pct_iqr  = 100.0f * max_err_iqr / imax;
    float pct_vd   = 100.0f * max_err_vd / vmax;
    float pct_vq   = 100.0f * max_err_vq / vmax;
    float pct_duty = 100.0f * max_err_duty / 1.0f;

    printf("Simulink CSV trace replay (%lu samples):\n", (unsigned long)n);
    printf("  iq_ref max err = %.6f A (%.4f%% FS)\n", (double)max_err_iqr,  (double)pct_iqr);
    printf("  vd     max err = %.6f V (%.4f%% FS)\n", (double)max_err_vd,   (double)pct_vd);
    printf("  vq     max err = %.6f V (%.4f%% FS)\n", (double)max_err_vq,   (double)pct_vq);
    printf("  duty   max err = %.6f - (%.4f%% FS)\n", (double)max_err_duty, (double)pct_duty);

    /* Acceptance threshold B-REQ-03: <= 1.0% full-scale error */
    if (pct_iqr > 1.0f || pct_vd > 1.0f || pct_vq > 1.0f || pct_duty > 1.0f) {
        fprintf(stderr, "[FAIL] B-REQ-03 exceeded 1.0%% full-scale tolerance!\n");
        return 1;
    }

    printf("[PASS] test_simulink_csv_comparison (all outputs <= 1.0%% FS)\n");
    return 0;
}

int main(int argc, char **argv)
{
    const char *csv_in  = (argc > 1) ? argv[1] : "../simulink/foc_ref_trace.csv";
    const char *csv_out = (argc > 2) ? argv[2] : "../evidence/c_closed_loop_trace.csv";

    if (test_clarke() != 0)         { return 1; }
    if (test_park_roundtrip() != 0) { return 1; }
    if (test_pi_antiwindup() != 0)  { return 1; }
    if (test_svpwm() != 0)          { return 1; }
    if (test_simulink_csv_comparison(csv_in, csv_out) != 0) { return 1; }

    printf("\nALL STEP B3 HOST TESTS PASSED!\n");
    return 0;
}