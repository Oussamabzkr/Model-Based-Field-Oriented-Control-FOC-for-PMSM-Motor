# Project B — Software Requirements Specification (FOC for PMSM)

## 1. Scope and System Context
- **Target Hardware:** STM32F407VET6 (Cortex-M4F at $168\text{ MHz}$ with hardware FPU, `TIM1` advanced timer).
- **Validation Scope:** Target-validated in closed loop on the STM32F407 against an on-chip discrete-time PMSM plant model (no physical motor or 3-phase inverter stage).
- **Control Architecture:** Cascaded Field-Oriented Control (FOC) with an inner $dq$-axis current loop ($I_d = 0$ strategy) running at the PWM frequency ($20\text{ kHz}$) and an outer mechanical speed loop.

## 2. Requirements Table

| ID | Category | Requirement Description | Acceptance Criteria | Verification Method |
| :--- | :--- | :--- | :--- | :--- |
| **B-REQ-01** | PWM Generation | Configure `TIM1` on STM32F407 to generate 3-phase center-aligned complementary PWM signals on `PA8`/`PB13` (Phase A), `PA9`/`PB14` (Phase B), and `PA10`/`PB15` (Phase C) at $f_{\text{pwm}} = 20\text{ kHz}$ ($T_s = 50\ \mu\text{s}$) with hardware dead-time insertion. | Measured PWM frequency is $20\text{ kHz} \pm 0.1\%$ and dead time between high-side and low-side complementary edges is $\ge 500\text{ ns}$. | Logic analyzer capture (Step B4) |
| **B-REQ-02** | ADC Synchronization | Configure `TIM1` trigger output (`TRGO` / `CC4`) to trigger ADC conversion synchronously at the center of the PWM period (zero-vector midpoint). | Logic analyzer confirms ADC trigger/sampling pulse aligns with the midpoint of the center-aligned PWM active window. | Logic analyzer capture (Step B4) |
| **B-REQ-03** | Portable FOC Library | Implement `clarke`, `park`, `inv_park`, `pi_controller` (with clamping anti-windup), and `svpwm` in portable single-precision float C (`firmware/Core/Src/foc/`), free of hardware dependencies. | Host `gcc` unit tests match reference Simulink CSV traces within $\le 1\%$ of full-scale output across all test vectors. | Host `gcc` test suite (Step B3) |
| **B-REQ-04** | Closed-Loop Regulation | Execute the FOC current controller and on-chip PMSM plant model in closed loop on the STM32F407 and stream decimated telemetry ($i_d, i_q, \omega_m$) over UART. | Step responses in speed and $q$-axis current are stable with zero steady-state error and match Simulink overlay plots. | On-target UART log vs. Simulink overlay (Steps B5, B6) |
| **B-REQ-05** | Real-Time Execution Budget | Measure total FOC controller ISR execution time (excluding the simulated plant step) using the Cortex-M4 DWT cycle counter (`DWT->CYCCNT`). | Worst-case FOC ISR execution time is $< 50\%$ of the $50\ \mu\text{s}$ PWM period ($< 25\ \mu\text{s}$, or $< 4\,200$ cycles at $168\text{ MHz}$). | DWT cycle counter measurement table (Step B7) |
| **B-REQ-06** | Hardware Over-Current Protection | Configure `TIM1_BKIN` (`PB12`) to asynchronously disable all six PWM outputs upon an emulated over-current fault trigger (external switch or ADC threshold). | All PWM outputs transition to their safe inactive state in hardware without CPU intervention; trip time is measured and recorded. | Logic analyzer trip-time capture (Step B8) |