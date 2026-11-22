# Project B — PMSM Plant Model & Reference Frame Conventions

## 1. Coordinate Frame & Transformation Conventions
To guarantee bit-exact consistency between the Simulink model (Step B2), the host-tested C library (Step B3), and the STM32F407 target firmware (Step B5), all modules adhere to the following conventions:

1. **Alignment:** At electrical rotor angle $\theta_e = 0\text{ rad}$, the rotor permanent magnet $d$-axis is aligned with the magnetic axis of stator phase $a$.
2. **Balanced 3-Phase Assumption:** $i_a + i_b + i_c = 0$, allowing phase $c$ current to be reconstructed as $i_c = -(i_a + i_b)$.
3. **Amplitude-Invariant Clarke Transform ($abc \rightarrow \alpha\beta$):**
   $$\begin{bmatrix} i_\alpha \\ i_\beta \end{bmatrix} = \begin{bmatrix} 1 & 0 \\ \frac{1}{\sqrt{3}} & \frac{2}{\sqrt{3}} \end{bmatrix} \begin{bmatrix} i_a \\ i_b \end{bmatrix}$$
4. **Park Transform ($\alpha\beta \rightarrow dq$):**
   $$\begin{bmatrix} i_d \\ i_q \end{bmatrix} = \begin{bmatrix} \cos\theta_e & \sin\theta_e \\ -\sin\theta_e & \cos\theta_e \end{bmatrix} \begin{bmatrix} i_\alpha \\ i_\beta \end{bmatrix}$$
5. **Inverse Park Transform ($dq \rightarrow \alpha\beta$):**
   $$\begin{bmatrix} v_\alpha \\ v_\beta \end{bmatrix} = \begin{bmatrix} \cos\theta_e & -\sin\theta_e \\ \sin\theta_e & \cos\theta_e \end{bmatrix} \begin{bmatrix} v_d \\ v_q \end{bmatrix}$$

---

## 2. Continuous-Time PMSM & Ideal Inverter Equations

### 2.1 Ideal 2-Level Voltage Source Inverter
Given phase PWM duty cycles $d_a, d_b, d_c \in [0, 1]$ and DC bus voltage $V_{dc}$, the instantaneous phase-to-neutral stator voltages are:

$$v_a = \frac{V_{dc}}{3}(2d_a - d_b - d_c)$$

$$v_b = \frac{V_{dc}}{3}(2d_b - d_a - d_c)$$

$$v_c = \frac{V_{dc}}{3}(2d_c - d_a - d_b)$$

Applying the Clarke and Park transforms yields the applied stator voltages $v_d$ and $v_q$ in the rotor reference frame.

### 2.2 Stator Electrical Dynamics ($dq$ Frame)
For a surface-mounted PMSM (SPMSM) with $L_d = L_q = L_s$:

$$v_d = R_s i_d + L_d \frac{di_d}{dt} - \omega_e L_q i_q$$

$$v_q = R_s i_q + L_q \frac{di_q}{dt} + \omega_e (L_d i_d + \psi_f)$$

### 2.3 Electromagnetic Torque & Mechanical Dynamics
$$T_e = \frac{3}{2} p \left( \psi_f i_q + (L_d - L_q) i_d i_q \right) = \frac{3}{2} p \psi_f i_q$$

$$J \frac{d\omega_m}{dt} = T_e - T_L - B \omega_m$$

$$\omega_e = p\,\omega_m, \qquad \frac{d\theta_e}{dt} = \omega_e \pmod{2\pi}$$

---

## 3. Discretization for On-Chip Plant Simulation (Step B5)
When running on the STM32F407, the plant state vector $\mathbf{x} = [i_d, i_q, \omega_m, \theta_e]^T$ is updated once per PWM period ($T_s = 50\ \mu\text{s}$) using Forward Euler integration in a separate, lower-priority step outside the FOC controller ISR timing window:

$$i_d[k+1] = i_d[k] + \frac{T_s}{L_d} \left( v_d[k] - R_s i_d[k] + \omega_e[k] L_q i_q[k] \right)$$

$$i_q[k+1] = i_q[k] + \frac{T_s}{L_q} \left( v_q[k] - R_s i_q[k] - \omega_e[k] (L_d i_d[k] + \psi_f) \right)$$

$$\omega_m[k+1] = \omega_m[k] + \frac{T_s}{J} \left( T_e[k] - T_L[k] - B \omega_m[k] \right)$$

$$\theta_e[k+1] = \left( \theta_e[k] + T_s\,p\,\omega_m[k+1] \right) \pmod{2\pi}$$

*Numerical stability check:* The stator electrical time constant is $\tau_e = L_s / R_s = 1.2\text{ ms} = 24\,T_s$, which gives a Forward Euler pole at $1 - T_s/\tau_e \approx 0.958$, well inside the unit circle.

---

## 4. Assumed Motor & System Parameters
*Note: No physical PMSM is connected in the core configuration. The parameters below are assumed from a typical $24\text{ V}$ small surface-mounted servo/gimbal PMSM datasheet for modeling and on-target closed-loop validation.*

| Parameter | Symbol | Value | Unit | Notes |
| :--- | :---: | :---: | :---: | :--- |
| DC bus voltage | $V_{dc}$ | $24.0$ | $\text{V}$ | Nominal inverter supply |
| Pole pairs | $p$ | $4$ | - | 8-pole rotor |
| Stator phase resistance | $R_s$ | $0.50$ | $\Omega$ | Line-to-neutral |
| $d$-axis stator inductance | $L_d$ | $0.60 \times 10^{-3}$ | $\text{H}$ | SPMSM ($L_d = L_q$) |
| $q$-axis stator inductance | $L_q$ | $0.60 \times 10^{-3}$ | $\text{H}$ | $\tau_e = L_s/R_s = 1.2\text{ ms}$ |
| Permanent magnet flux linkage | $\psi_f$ | $0.012$ | $\text{Wb}$ | Peak phase flux linkage |
| Rotor moment of inertia | $J$ | $2.0 \times 10^{-5}$ | $\text{kg}\cdot\text{m}^2$ | Includes virtual shaft load |
| Viscous friction coefficient | $B$ | $1.0 \times 10^{-4}$ | $\text{N}\cdot\text{m}\cdot\text{s/rad}$ | Mechanical damping |
| Maximum phase current | $I_{\max}$ | $5.0$ | $\text{A}$ | Peak phase amplitude limit |
| Nominal no-load speed | $\omega_{m,\text{nom}}$ | $300.0$ | $\text{rad/s}$ | $\approx 2\,865\text{ RPM}$ |
| PWM & current loop frequency | $f_{\text{pwm}}$ | $20\,000$ | $\text{Hz}$ | $T_s = 50\ \mu\text{s}$ |
| Speed loop frequency | $f_{\text{spd}}$ | $2\,000$ | $\text{Hz}$ | $T_{s,\text{spd}} = 500\ \mu\text{s}$ ($10:1$ decimation) |