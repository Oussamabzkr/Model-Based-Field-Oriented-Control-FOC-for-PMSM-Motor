%% init_foc_params.m — Base Workspace Parameters for Step B2 (R2018)
clear; clc;

% Assumed PMSM & Inverter Parameters (Step B1)
Vdc   = 24.0;          % DC bus voltage [V]
p     = 4;             % Pole pairs [-]
Rs    = 0.50;          % Stator phase resistance [Ohm]
Ls    = 0.60e-3;       % Stator inductance Ld = Lq [H]
psif  = 0.012;         % Permanent magnet flux linkage [Wb]
J     = 2.0e-5;        % Rotor inertia [kg*m^2]
B     = 1.0e-4;        % Viscous friction [N*m*s/rad]
Imax  = 5.0;           % Max peak phase current [A]

% Derived Constants
Kt    = 1.5 * p * psif;   % Torque constant = 0.0720 N*m/A
Vmax  = Vdc / sqrt(3);    % Linear SVPWM phase peak limit = 13.8564 V

% Sample Times
Ts    = 50e-6;         % 20 kHz PWM / current loop sample period [s]
Ts_w  = 500e-6;        % 2 kHz outer speed loop sample period [s]

% Current Loop PI Gains (1 kHz bandwidth, pole-zero cancellation)
w_cc  = 2 * pi * 1000;
Kp_i  = w_cc * Ls;     % 3.7699 V/A
Ki_i  = w_cc * Rs;     % 3141.5927 V/(A*s)

% Speed Loop PI Gains (50 Hz bandwidth, damping zeta = 0.85)
w_sc  = 2 * pi * 50;
zeta  = 0.85;
Kp_w  = (2 * zeta * w_sc * J - B) / Kt;  % 0.1470 A/(rad/s)
Ki_w  = (w_sc^2 * J) / Kt;               % 27.4156 A/(rad/s*s)