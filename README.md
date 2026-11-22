# Model-Based Field-Oriented Control (FOC) for PMSM Motor
### Target-Validated on STM32F407VET6 (ARM Cortex-M4F @ 168 MHz)

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Build & Test](https://img.shields.io/badge/Host%20Test-Passing-brightgreen.svg)](#5-host-unit-testing--model-parity)
[![Target](https://img.shields.io/badge/Target-STM32F407VET6-orange.svg)](#1-hardware--system-architecture)
[![PWM Frequency](https://img.shields.io/badge/PWM-20%20kHz%20Center--Aligned-red.svg)](#1-hardware--system-architecture)
[![ISR Execution](https://img.shields.io/badge/ISR%20Load-11.0%25%20Max-success.svg)](#4-measured-performance--hardware-benchmarks)

---

## 📌 Executive Summary

This repository contains an end-to-end implementation of a **cascaded Field-Oriented Control (FOC)** system for a surface-mounted Permanent Magnet Synchronous Motor (PMSM). The control pipeline—encompassing Clarke/Park transformations, $d$-$q$ axis PI current controllers with dynamic anti-windup, speed PI regulation, and Space Vector Pulse Width Modulation (SVPWM)—was modeled and tuned in **MATLAB/Simulink**, ported to a **standalone single-precision C99 library**, and **target-validated in real time on an STM32F407VET6 microcontroller**.

> ⚠️ **Validation Scope & Engineering Honesty:**  
> Closed-loop control execution was target-validated on real hardware using an **on-chip discrete PMSM plant model** running inside the $20\text{ kHz}$ ADC interrupt routine. **No physical 3-phase inverter or electric motor was connected** (Optional Hardware Extension B9 not populated). Real micro-architectural parameters—including hardware PWM generation, complementary output dead-time, injected ADC triggering, cycle-accurate FPU execution timing, and asynchronous hardware break protection—were fully verified on physical silicon.

---

## 🗂 Architecture & System Overview

```text
               +----------------------------------------------------------------------------------+
               |                           STM32F407VET6 Target Hardware                          |
               |                                                                                  |
  w_ref        |   +-------------------+      iq_ref      +-------------------+   vd,vq           |
 ------------->|   | Speed Controller  |----------------->|Current Controllers|----------+        |
 (150 rad/s)   |   | (2 kHz Outer Loop)|                  | (20 kHz Inner Loop|          |        |
               |   +-------------------+                  +-------------------+          v        |
               |             ^                                      ^             +--------------+|
               |             |                                      |             | Inv Park     ||
               |             |                                      +-------------| & SVPWM      ||
               |             |                                   id,iq            +--------------+|
               |             |                                                           |        |
               |             |    +----------------------------------+                   v        |
               |             |    |   On-Chip Discrete PMSM Plant    | da,db,dc   +--------------+|
               |             +----| (State-Space Stepped at 20 kHz)  |<-----------| TIM1 3-Phase ||
               |               wm |                                  |            | PWM (20 kHz) ||
               |                  +----------------------------------+            +--------------+|
               |                                                                         |        |
               +-------------------------------------------------------------------------|--------+
                                                                                         v
                                                                             Physical Pin Signals:
                                                                             - PA8/PA9/PA10 (PWM+)
                                                                             - PB13/PB14/PB15 (PWM-)
                                                                             - PB12 (TIM1_BKIN Switch)
```

### Key Engineering Features
1. **Model-to-Code Pipeline:** Continuous-time physical modeling in Simulink $\rightarrow$ discretized C99 implementation with explicit single-precision zero-order hold ($T_s = 50\ \mu\text{s}$).
2. **Deterministic Timing Execution:** $20\text{ kHz}$ current loops timed via hardware `TIM1` update event and `ADC1` injected triggers.
3. **Hardware Fail-Safe Over-Current Protection:** Asynchronous shutoff of all PWM outputs triggered via `TIM1_BKIN` (`PB12`), operating independently of the CPU core state.
4. **FPU Optimization:** Built with ARM GCC `-O2` utilizing the hardware `FPv4-SP-D16` Floating Point Unit.

---

## 🛠 Plant Parameters & Control Specifications

The assumed motor parameters reflect a typical low-voltage surface-mounted PMSM:

| Parameter | Symbol | Value | Unit |
| :--- | :--- | :--- | :--- |
| **DC Bus Voltage** | $V_{dc}$ | $24.0$ | $\text{V}$ |
| **Maximum Phase Voltage (Linear SVPWM)** | $V_{\max} = V_{dc}/\sqrt{3}$ | $13.856$ | $\text{V}$ |
| **Pole Pairs** | $p$ | $4$ | — |
| **Stator Phase Resistance** | $R_s$ | $0.50$ | $\Omega$ |
| **Stator Inductance** | $L_d = L_q = L_s$ | $0.60$ | $\text{mH}$ |
| **PM Flux Linkage** | $\psi_f$ | $0.012$ | $\text{Wb}$ |
| **Rotor Inertia** | $J$ | $2.0 \times 10^{-5}$ | $\text{kg}\cdot\text{m}^2$ |
| **Viscous Friction Coefficient** | $B$ | $1.0 \times 10^{-4}$ | $\text{N}\cdot\text{m}\cdot\text{s/rad}$ |
| **Current Loop Tuning** ($\omega_{cc} = 2\pi \cdot 1000\text{ rad/s}$) | $K_{p,i}$ / $K_{i,i}$ | $3.7699$ / $3141.59$ | $\Omega$ / $\Omega\cdot\text{s}^{-1}$ |
| **Speed Loop Tuning** ($\omega_{sc} = 2\pi \cdot 50\text{ rad/s}$, $\zeta = 0.85$) | $K_{p,\omega}$ / $K_{i,\omega}$ | $0.14696$ / $27.416$ | $\text{A}\cdot\text{s/rad}$ / $\text{A}\cdot\text{rad}^{-1}$ |

---

## 📊 Measured Performance & Hardware Benchmarks

### 1. Real-Time ISR Execution Timing (`DWT->CYCCNT`)
Measured using the ARM Cortex-M4 Data Watchpoint and Trace (`DWT`) cycle counter at $168\text{ MHz}$ core clock (`-O2` optimization):

| Benchmark Parameter | Cycles | Time ($\mu\text{s}$) | % of PWM Slot ($50\ \mu\text{s}$) | Status |
| :--- | :--- | :--- | :--- | :--- |
| **Nominal Controller ISR Time** | `891` | **$5.30\ \mu\text{s}$** | **$10.6\%$** | **PASS** ($< 50\%$) |
| **Worst-Case Peak ISR Time** | `920` | **$5.48\ \mu\text{s}$** | **$11.0\%$** | **PASS** ($< 50\%$) |
| **Plant Simulation Execution** | `801` | **$4.77\ \mu\text{s}$** | **$9.5\%$** | — |
| **Total Hardware ISR Slot** | `1692` | **$10.07\ \mu\text{s}$** | **$20.1\%$** | **PASS** |

### 2. Hardware Over-Current Break Protection (`TIM1_BKIN`)
Safety protection verified via external hardware switch pulling `PB12` (`TIM1_BKIN`) to `GND`:

```text
[ Switch Close (PB12 -> GND) ] ===(Hardware Async Gate)===> [ BDTR.MOE = 0 ] (Outputs Disabled)
                                                             Latency: <= 11.9 ns (<= 2 TIM1 cycles)
```

* **Live CPU Execution:** Upon switch closure, `TIM1->BDTR.MOE` is immediately cleared to `0`, halting PWM generation. `HAL_TIMEx_BreakCallback` sets `g_hw_break_tripped = 1`.
* **Halted CPU (Breakpoint) Test:** When `PB12` is pulled low while the Cortex-M4 core is paused in debug mode, `BDTR.MOE` drops from `1` to `0` instantly, proving **zero software dependency** for hardware fault trips.

---

## 🎯 Host Unit Testing & Model Parity

A host-based test harness (`make test` via GCC) verifies parity between the discrete MATLAB/Simulink reference model and the target C99 implementation across a $3,001$-step ($0.15\text{ s}$) transient scenario ($150\text{ rad/s}$ speed step at $0.01\text{ s}$, $0.10\text{ N}\cdot\text{m}$ load torque step at $0.08\text{ s}$):

| Signal Parameter | Full-Scale (FS) Range | Max Absolute Error ($\text{Ref vs. Target}$) | Relative Error (% FS) |
| :--- | :--- | :--- | :--- |
| **Mechanical Speed ($\omega_m$)** | $150.0\text{ rad/s}$ | $0.000089\text{ rad/s}$ | **$0.0001\%$** |
| **q-Axis Current ($i_q$)** | $5.0\text{ A}$ | $0.000022\text{ A}$ | **$0.0004\%$** |
| **d-Axis Current ($i_d$)** | $5.0\text{ A}$ | $0.000005\text{ A}$ | **$0.0001\%$** |
| **d-Axis Voltage ($v_d$)** | $13.856\text{ V}$ | $0.000011\text{ V}$ | **$0.0001\%$** |
| **q-Axis Voltage ($v_q$)** | $13.856\text{ V}$ | $0.000083\text{ V}$ | **$0.0006\%$** |

```text
Target-vs-Reference Signal Parity (Overlay Verified):
Speed Error:   [||||||||||||||||||||||||||||||||||||||||] Max: 0.000089 rad/s (PASS)
Current Error: [||||||||||||||||||||||||||||||||||||||||] Max: 0.000022 A      (PASS)
Voltage Error: [||||||||||||||||||||||||||||||||||||||||] Max: 0.000083 V      (PASS)
```

---

## 📁 Repository Structure

```text
Model-Based Field-Oriented Control (FOC) for PMSM Motor/
├── docs/                                  # Technical specifications & requirement definitions
│   ├── plant_model.md                     # Motor differential equations & discretized state space
│   └── requirements.md                    # System functional & timing requirement specifications
├── evidence/                              # Target validation artifacts & test reports
│   ├── b2_step_responses.png              # MATLAB step response dynamic performance plots
│   ├── b3_host_test_log.txt               # Automated C99 unit test execution log
│   ├── b6_simulink_vs_stm32_overlay.svg   # 3-Panel Target vs. Simulink overlay comparison
│   ├── b6_target_vs_ref_report.txt        # Full-scale numerical parity error report
│   ├── c_closed_loop_trace.csv            # Host reference golden trace dataset
│   └── stm32_hil_trace.csv                # Hardware UART telemetry capture (301 samples)
├── firmware/                              # Embedded C target implementation
│   └── foc-pmsm/
│       ├── Core/Inc/                      # FOC & Plant headers (foc_math.h, foc_hw.h, pmsm_plant.h)
│       ├── Core/Src/                      # FOC math logic, hardware driver, & ISR handler
│       └── foc-pmsm.ioc                   # STM32CubeMX hardware peripheral configuration
├── simulink/                              # Model-Based Design assets
│   ├── foc_pmsm_r2018.slx                 # Simulink FOC system simulation model
│   ├── init_foc_params.m                  # Script initializing parameters & controller gains
│   └── plot_and_export_b2.m               # Verification plot generation & CSV export utility
└── test/                                  # Host validation harness
    ├── test_foc.c                         # Unit testing suite comparing C lib vs CSV traces
    └── Makefile                           # Host GCC build & execution configuration
```

---

## 🚀 How to Build & Reproduce

### 1. Host C99 Unit Test Suite (Linux / WSL)
Execute the host validation suite against the Simulink golden reference trace:
```bash
cd test/
make test
```

### 2. Embedded Firmware Build (STM32CubeIDE / GNU Arm Toolchain)
1. Open STM32CubeIDE and import `firmware/foc-pmsm/`.
2. Ensure compiler settings use `-O2` optimization and Hard FP (`-mfpu=fpv4-sp-d16 -mfloat-abi=hard`).
3. Connect an ST-Link V2 to the **Devebox STM32F407VET6** board.
4. Build and flash the project (`Ctrl+B` $\rightarrow$ `F11`).

### 3. Real-Time Telemetry & Break Test
1. Connect a USB-to-TTL adapter: `PA2` (TX) $\rightarrow$ RX, `PA3` (RX) $\rightarrow$ TX, `GND` $\rightarrow$ GND (`115200` baud).
2. Wire a physical switch between `PB12` (`TIM1_BKIN`) and `GND`.
3. Press **Reset** on the board to stream the $301$-sample HIL trace to your terminal.
4. Close the switch to observe immediate hardware latching (`BDTR.MOE = 0`).

---

## 📜 License & Acknowledgments

Developed as part of the **Powertrain Embedded Lab Portfolio**. Designed following automotive software practices (ASPICE process traceability, ISO 26262 functional safety break path principles).

**Author:** Oussama Bouzakoura  
**Contact:** [LinkedIn](https://linkedin.com/in/oussamabouzakoura) | [Email](mailto:bouzakouraoussama@gmail.com)# Model-Based-Field-Oriented-Control-FOC-for-PMSM-Motor
