#include <math.h>
#include "main.h"
#include "foc_hw.h"
#include <stdio.h>
#include <string.h>

volatile uint32_t g_isr_period_cyc = 0U;  /* Expected: ~8400 cycles (50.0 us) */
volatile uint32_t g_isr_exec_cyc   = 0U;  /* Expected: < 840 cycles (< 5.0 us) */
static   uint32_t s_last_entry_cyc = 0U;


//phase3 began
extern UART_HandleTypeDef huart2;

volatile uint32_t g_ctrl_exec_cyc     = 0U;
volatile uint32_t g_ctrl_exec_max_cyc = 0U;
volatile uint32_t g_plant_exec_cyc    = 0U;
//phase3 end
//phase4 began
volatile uint8_t  g_hw_break_tripped  = 0U;
volatile uint32_t g_break_irq_cyc     = 0U;
volatile float    g_break_hw_trip_ns  = 0.0f;
//phase4 end
/* CubeMX-generated peripheral handles from main.c */
extern TIM_HandleTypeDef htim1;
extern ADC_HandleTypeDef hadc1;

foc_ctrl_t g_foc_ctrl;
pmsm_plant_t g_pmsm_plant;
volatile foc_hw_telemetry_t g_foc_telem;

/* Shunt amplifier & resistor divider calibration constants (for Step C) */
#define ADC_FULL_SCALE      4095.0f
#define ADC_VREF_VOLT       3.3f
#define SHUNT_GAIN_V_PER_A  0.20f   /* e.g., 10 mOhm shunt * 20 V/V CSA */
#define VDC_DIVIDER_RATIO   11.0f   /* e.g., (100k + 10k) / 10k */

static float s_openloop_theta = 0.0f;

//phase2 began
typedef struct {
    float time_s;
    float wm;
    float iq;
    float id;
    float vd;
    float vq;
} hil_sample_t;

#define HIL_TRACE_LEN 301U
volatile hil_sample_t g_hil_trace[HIL_TRACE_LEN];
volatile uint8_t g_hil_trace_done = 0U;
//phase2 end

void foc_hw_init(void)
{
    const float vdc  = 24.0f;
    const float p    = 4.0f;
    const float rs   = 0.50f;
    const float ls   = 0.60e-3f;
    const float psif = 0.012f;
    const float j    = 2.0e-5f;
    const float b    = 1.0e-4f;
    const float imax = 5.0f;

    const float w_cc = FOC_TWO_PI * 1000.0f;
    const float kp_i = w_cc * ls;
    const float ki_i = w_cc * rs;

    const float w_sc = FOC_TWO_PI * 50.0f;
    const float zeta = 0.85f;
    const float kt   = 1.5f * p * psif;
    const float kp_w = (2.0f * zeta * w_sc * j - b) / kt;
    const float ki_w = (w_sc * w_sc * j) / kt;

    foc_ctrl_init(&g_foc_ctrl, vdc, imax,
                  kp_i, ki_i, FOC_TS_SEC,
                  kp_w, ki_w, FOC_TS_SPEED_SEC,
                  10U);

    pmsm_plant_init(&g_pmsm_plant, vdc, p, rs, ls, psif, j, b, FOC_TS_SEC);
    s_openloop_theta = 0.0f;


   CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
   DWT->CYCCNT = 0U;
   DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
//phase4 degan
   g_hw_break_tripped = 0U;
   g_break_irq_cyc    = 0U;
   g_break_hw_trip_ns = 0.0f;
//phase4 end

}

void foc_hw_set_duty(foc_abc_t duty)
{
    uint32_t ccr1 = (uint32_t)(duty.a * (float)FOC_TIM1_ARR + 0.5f);
    uint32_t ccr2 = (uint32_t)(duty.b * (float)FOC_TIM1_ARR + 0.5f);
    uint32_t ccr3 = (uint32_t)(duty.c * (float)FOC_TIM1_ARR + 0.5f);

    if (ccr1 > FOC_TIM1_ARR) { ccr1 = FOC_TIM1_ARR; }
    if (ccr2 > FOC_TIM1_ARR) { ccr2 = FOC_TIM1_ARR; }
    if (ccr3 > FOC_TIM1_ARR) { ccr3 = FOC_TIM1_ARR; }

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr2);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, ccr3);
}

void foc_hw_start(void)
{
    /* Set safe 50% neutral duty before enabling gate outputs */
    foc_abc_t neutral = { 0.5f, 0.5f, 0.5f };
    foc_hw_set_duty(neutral);

    /* Ensure CH4 trigger pulse sits 2 ticks before peak (ARR = 4200) */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, FOC_TIM1_ARR - 2U);

    /* Start ADC1 Injected conversions FIRST so no trigger edge is missed */
    HAL_ADCEx_InjectedStart_IT(&hadc1);

    /* Start TIM1 CH4 (TRGO generator) and all 3 complementary PWM pairs */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    //phase4 began
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);
    //phase4 end
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
}

void foc_hw_stop(void)
{
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_4);
    HAL_ADCEx_InjectedStop_IT(&hadc1);
}

void foc_hw_adc_isr_handler(uint16_t raw_ia, uint16_t raw_ib, uint16_t raw_vdc)
{


	uint32_t t_start = DWT->CYCCNT;
	if (s_last_entry_cyc != 0U) {
	    g_isr_period_cyc = t_start - s_last_entry_cyc;
	}
	s_last_entry_cyc = t_start;



    /* Raise PD12 profiling pin at ISR entry */
    GPIOD->BSRR = GPIO_PIN_12;

    g_foc_telem.raw_ia  = raw_ia;
    g_foc_telem.raw_ib  = raw_ib;
    g_foc_telem.raw_vdc = raw_vdc;

    float v_ia  = ((float)raw_ia  / ADC_FULL_SCALE) * ADC_VREF_VOLT;
    float v_ib  = ((float)raw_ib  / ADC_FULL_SCALE) * ADC_VREF_VOLT;
    float v_bus = ((float)raw_vdc / ADC_FULL_SCALE) * ADC_VREF_VOLT;

    g_foc_telem.ia_amp   = (v_ia - 1.65f) / SHUNT_GAIN_V_PER_A;
    g_foc_telem.ib_amp   = (v_ib - 1.65f) / SHUNT_GAIN_V_PER_A;
    g_foc_telem.vdc_volt = v_bus * VDC_DIVIDER_RATIO;

#if (FOC_ACTIVE_MODE == FOC_MODE_B4_OPENLOOP)
    /* Open-loop 10 Hz electrical SVPWM vector (|V| = 6.0 V on 24 V bus) */
    const float fe_hz = 10.0f;
    s_openloop_theta += FOC_TWO_PI * fe_hz * FOC_TS_SEC;
    if (s_openloop_theta >= FOC_TWO_PI) {
        s_openloop_theta -= FOC_TWO_PI;
    }

    foc_dq_t v_dq  = { 0.0f, 6.0f };
    foc_ab_t v_ab  = foc_inv_park(v_dq, sinf(s_openloop_theta), cosf(s_openloop_theta));
    foc_abc_t duty = foc_svpwm(v_ab, 24.0f);

    foc_hw_set_duty(duty);
    g_foc_telem.last_vdq  = v_dq;
    g_foc_telem.last_duty = duty;
//phase3 began
#elif (FOC_ACTIVE_MODE == FOC_MODE_B5_ONCHIP_HIL)
    float w_ref = (g_foc_telem.isr_count >= 200U) ? 150.0f : 0.0f;
    float tl    = (g_foc_telem.isr_count >= 1600U) ? 0.10f : 0.0f;
    float ia_m = 0.0f, ib_m = 0.0f;
    pmsm_plant_phase_currents(&g_pmsm_plant, &ia_m, &ib_m);

    /* 1. Measure ONLY the FOC controller execution cycles (Step B7) */
    uint32_t t_ctrl_start = DWT->CYCCNT;
    foc_dq_t idq_m, vdq_cmd;
    foc_abc_t duty = foc_ctrl_step(&g_foc_ctrl, w_ref, g_pmsm_plant.wm,
                                   ia_m, ib_m, g_pmsm_plant.theta_e,
                                   &idq_m, &vdq_cmd);
    foc_hw_set_duty(duty);
    uint32_t ctrl_cyc = DWT->CYCCNT - t_ctrl_start;
    g_ctrl_exec_cyc = ctrl_cyc;
    if (ctrl_cyc > g_ctrl_exec_max_cyc) {
        g_ctrl_exec_max_cyc = ctrl_cyc;
    }

    /* 2. Step the on-chip PMSM plant separately (Step B5) */
    uint32_t t_plant_start = DWT->CYCCNT;
    pmsm_plant_step(&g_pmsm_plant, duty, tl);
    g_plant_exec_cyc = DWT->CYCCNT - t_plant_start;

    g_foc_telem.last_idq  = idq_m;
    g_foc_telem.last_vdq  = vdq_cmd;
    g_foc_telem.last_duty = duty;

    if ((g_foc_telem.isr_count % 10U == 0U) && ((g_foc_telem.isr_count / 10U) < HIL_TRACE_LEN)) {
        uint32_t idx = g_foc_telem.isr_count / 10U;
        g_hil_trace[idx].time_s = (float)g_foc_telem.isr_count * FOC_TS_SEC;
        g_hil_trace[idx].wm     = g_pmsm_plant.wm;
        g_hil_trace[idx].iq     = g_pmsm_plant.iq;
        g_hil_trace[idx].id     = g_pmsm_plant.id;
        g_hil_trace[idx].vd     = vdq_cmd.d;
        g_hil_trace[idx].vq     = vdq_cmd.q;
        if (idx == (HIL_TRACE_LEN - 1U)) {
            g_hil_trace_done = 1U;
        }
    }
#endif
    //phase3 end
/*
#elif (FOC_ACTIVE_MODE == FOC_MODE_B5_ONCHIP_HIL)
    // Closed-loop FOC running against the on-chip discrete PMSM plant
    float w_ref = (g_foc_telem.isr_count >= 200U) ? 150.0f : 0.0f;
    float tl    = (g_foc_telem.isr_count >= 1600U) ? 0.10f : 0.0f;
    float ia_m = 0.0f, ib_m = 0.0f;
    pmsm_plant_phase_currents(&g_pmsm_plant, &ia_m, &ib_m);

    foc_dq_t idq_m, vdq_cmd;
    foc_abc_t duty = foc_ctrl_step(&g_foc_ctrl, w_ref, g_pmsm_plant.wm,
                                   ia_m, ib_m, g_pmsm_plant.theta_e,
                                   &idq_m, &vdq_cmd);
    foc_hw_set_duty(duty);
    pmsm_plant_step(&g_pmsm_plant, duty, tl);
    //phase2 began
    if ((g_foc_telem.isr_count % 10U == 0U) && ((g_foc_telem.isr_count / 10U) < HIL_TRACE_LEN)) {
            uint32_t idx = g_foc_telem.isr_count / 10U;
            g_hil_trace[idx].time_s = (float)g_foc_telem.isr_count * FOC_TS_SEC;
            g_hil_trace[idx].wm     = g_pmsm_plant.wm;
            g_hil_trace[idx].iq     = g_pmsm_plant.iq;
            g_hil_trace[idx].id     = g_pmsm_plant.id;
            g_hil_trace[idx].vd     = vdq_cmd.d;
            g_hil_trace[idx].vq     = vdq_cmd.q;
            if (idx == (HIL_TRACE_LEN - 1U)) {
                g_hil_trace_done = 1U;
            }
        }
    //phase2 end

    g_foc_telem.last_idq  = idq_m;
    g_foc_telem.last_vdq  = vdq_cmd;
    g_foc_telem.last_duty = duty;
#endif
*/
    g_foc_telem.isr_count++;

    /* Clear PD12 profiling pin at ISR exit */
    GPIOD->BSRR = ((uint32_t)GPIO_PIN_12 << 16U);

    g_isr_exec_cyc = DWT->CYCCNT - t_start;

}

/* HAL callback invoked automatically when ADC1 finishes the 3 injected ranks */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        uint16_t raw_ia  = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
        uint16_t raw_ib  = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
        uint16_t raw_vdc = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_3);
        foc_hw_adc_isr_handler(raw_ia, raw_ib, raw_vdc);
    }
}
//phse3 began
void foc_hw_uart_dump_trace(void)
{
    static uint8_t s_dumped = 0U;
    if (!g_hil_trace_done || s_dumped) {
        return;
    }
    s_dumped = 1U;

    char line[128];
    int len = snprintf(line, sizeof(line),
        "# DWT_CTRL_CYC=%lu DWT_CTRL_MAX_CYC=%lu DWT_PLANT_CYC=%lu PWM_PERIOD_CYC=%lu\r\n"
        "time_s,wm,iq,id,vd,vq\r\n",
        (unsigned long)g_ctrl_exec_cyc,
        (unsigned long)g_ctrl_exec_max_cyc,
        (unsigned long)g_plant_exec_cyc,
        (unsigned long)(FOC_TIM1_ARR * 2U));
    HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)len, 100U);

    for (uint32_t i = 0U; i < HIL_TRACE_LEN; i++) {
        len = snprintf(line, sizeof(line), "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\r\n",
            (double)g_hil_trace[i].time_s,
            (double)g_hil_trace[i].wm,
            (double)g_hil_trace[i].iq,
            (double)g_hil_trace[i].id,
            (double)g_hil_trace[i].vd,
            (double)g_hil_trace[i].vq);
        HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)len, 100U);
    }
    const char *done_msg = "# TRACE_END\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t *)done_msg, (uint16_t)strlen(done_msg), 100U);
}
//phase3 end


//phase4 began
void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        g_break_irq_cyc    = DWT->CYCCNT;
        g_hw_break_tripped = ((TIM1->BDTR & TIM_BDTR_MOE_Msk) == 0U) ? 1U : 0U;
        g_break_hw_trip_ns = (2.0f * 1e9f) / 168000000.0f; /* <= 2 TIM1 cycles = 11.9 ns */
    }
}
//phase4 end
