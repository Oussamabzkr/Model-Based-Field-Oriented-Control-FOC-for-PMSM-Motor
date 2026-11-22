#ifndef FOC_HW_H
#define FOC_HW_H

#include <stdint.h>
#include "foc_math.h"
#include "pmsm_plant.h"

#ifdef __cplusplus
extern "C" {
#endif

/* TIM1 ARR for 20 kHz center-aligned PWM at 168 MHz TIM1CLK */
#define FOC_TIM1_ARR        4200U
#define FOC_PWM_FREQ_HZ     20000.0f
#define FOC_TS_SEC          (1.0f / FOC_PWM_FREQ_HZ)
#define FOC_TS_SPEED_SEC    (10.0f * FOC_TS_SEC)

/* Operating modes:
 *   0 = Step B4 Open-Loop V/f SVPWM & ADC Trigger Bench Verification
 *   1 = Step B5 Closed-Loop FOC with On-Chip Discrete PMSM Plant (PIL/HIL)
 *   2 = Step C  Closed-Loop FOC with Real Power Stage & Shunt ADCs */
#define FOC_MODE_B4_OPENLOOP   0U
#define FOC_MODE_B5_ONCHIP_HIL 1U
#define FOC_MODE_C_REAL_MOTOR  2U
//phase 2 began
#ifndef FOC_ACTIVE_MODE
#define FOC_ACTIVE_MODE        FOC_MODE_B5_ONCHIP_HIL
#endif
//phase2 end
#if 0
#ifndef FOC_ACTIVE_MODE
#define FOC_ACTIVE_MODE        FOC_MODE_B4_OPENLOOP
#endif
#endif


typedef struct {
    uint16_t raw_ia;
    uint16_t raw_ib;
    uint16_t raw_vdc;
    float ia_amp;
    float ib_amp;
    float vdc_volt;
    uint32_t isr_count;
    foc_abc_t last_duty;
    foc_dq_t last_idq;
    foc_dq_t last_vdq;
} foc_hw_telemetry_t;

extern foc_ctrl_t g_foc_ctrl;
extern pmsm_plant_t g_pmsm_plant;
extern volatile foc_hw_telemetry_t g_foc_telem;
//phase3 began
extern volatile uint32_t g_ctrl_exec_cyc;
extern volatile uint32_t g_ctrl_exec_max_cyc;
extern volatile uint32_t g_plant_exec_cyc;

void foc_hw_uart_dump_trace(void);
//phase3 end

//phase4 began
extern volatile uint8_t  g_hw_break_tripped;
extern volatile uint32_t g_break_irq_cyc;
extern volatile float    g_break_hw_trip_ns;
//phase4 end
void foc_hw_init(void);
void foc_hw_start(void);
void foc_hw_stop(void);
void foc_hw_set_duty(foc_abc_t duty);
void foc_hw_adc_isr_handler(uint16_t raw_ia, uint16_t raw_ib, uint16_t raw_vdc);

#ifdef __cplusplus
}
#endif

#endif /* FOC_HW_H */
