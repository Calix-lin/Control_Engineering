# Control Experiment Report (Diamond Enhanced Edition)

**Date:** 12-Dec-2025 06:32:26

## 0. Environment
 - Matlab: 23.2.0.2859533 (R2023b) Update 10
 - Simulink model: Week6_Experiment

## 1. Task 1: First-Order System - Step Response and Parameters
| Setpoint | Gc(s) | B (Ns/m) | Type | Kss | Peak | OS% | Tau (meas) | Tau (theory) | Rise Time | Settling Time | SS Err |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1.00 | 1 | 1.00 | Open-loop | 0.991 | 1.000 | 0.00 | 2.000 | 1.000 | 2.197 | 4.917 | 8.842e-03 |
| 1.00 | 1 | 2.00 | Closed-loop | 0.500 | 0.500 | 0.00 | 10.000 | 0.500 | NaN | NaN | 5.001e-01 |
| 1.00 | 10 | 1.00 | Open-loop | 9.912 | 9.999 | 899.88 | 1.000 | 1.000 | 0.088 | NaN | 8.912e+00 |
| 1.00 | 10 | 11.00 | Closed-loop | 0.909 | 0.909 | 0.00 | 1.125 | 0.091 | 0.417 | NaN | 9.091e-02 |
| 1.00 | 1/s | NaN | Open-loop | 5.009 | 8.000 | 700.01 | - | - | 1.244 | NaN | 4.009e+00 |
| 1.00 | 1/s | NaN | Closed-loop | 1.042 | 1.163 | 16.30 | - | - | 1.648 | 9.074 | 4.245e-02 |
| 1.00 | (s+2)/s | NaN | Open-loop | 11.009 | 17.000 | 1600.01 | - | - | 0.609 | NaN | 1.001e+01 |
| 1.00 | (s+2)/s | NaN | Closed-loop | 1.005 | 1.067 | 6.69 | - | - | 1.126 | 4.732 | 5.348e-03 |
| 2.00 | 1 | 1.00 | Open-loop | 0.991 | 2.000 | 0.00 | 2.000 | 1.000 | 2.197 | 4.917 | 1.768e-02 |
| 2.00 | 1 | 2.00 | Closed-loop | 0.500 | 1.000 | 0.00 | 10.000 | 0.500 | NaN | NaN | 1.000e+00 |
| 2.00 | 10 | 1.00 | Open-loop | 9.912 | 19.998 | 899.88 | 1.000 | 1.000 | 0.088 | NaN | 1.782e+01 |
| 2.00 | 10 | 11.00 | Closed-loop | 0.909 | 1.818 | 0.00 | 1.125 | 0.091 | 0.417 | NaN | 1.818e-01 |
| 2.00 | 1/s | NaN | Open-loop | 5.009 | 16.000 | 700.01 | - | - | 1.244 | NaN | 8.018e+00 |
| 2.00 | 1/s | NaN | Closed-loop | 1.042 | 2.326 | 16.30 | - | - | 1.648 | 9.074 | 8.490e-02 |
| 2.00 | (s+2)/s | NaN | Open-loop | 11.009 | 34.000 | 1600.01 | - | - | 0.609 | NaN | 2.002e+01 |
| 2.00 | (s+2)/s | NaN | Closed-loop | 1.005 | 2.134 | 6.69 | - | - | 1.126 | 4.732 | 1.070e-02 |

## 2. Task 2: Second-Order System (Open/Closed Loop & B)
| Setpoint | Gc(s) | B (Ns/m) | Type | Kss | Peak | OS% | Rise Time | Settling Time | SS Err |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1.00 | 1 | 8.00 | Open-Loop | 1.000 | 1.229 | 22.89 | 0.152 | 1.840 | 0.00e+00 |
| 1.00 | 1 | 8.00 | Closed-Loop | 0.500 | 0.696 | 0.00 | NaN | NaN | 5.00e-01 |

## 3. Damping Ratio Sweep Table
| Zeta | B(Ns/m) | Peak | OS% | Settling | Rise | SimWd | TheoWd | ISE | SSerr |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 0.050 | 1.00 | 1.854 | 85.45 | 8.601 | 0.106 | 9.987 | 9.99 | 1.50e+00 | 6.95e-05 |
| 0.100 | 2.00 | 1.729 | 72.92 | 4.838 | 0.110 | 9.950 | 9.95 | 1.26e+00 | 5.10e-07 |
| 0.200 | 4.00 | 1.527 | 52.66 | 2.960 | 0.120 | 9.800 | 9.80 | 1.15e+00 | 1.85e-13 |
| 0.300 | 6.00 | 1.372 | 37.23 | 2.123 | 0.132 | 9.574 | 9.54 | 1.11e+00 | 4.88e-15 |
| 0.400 | 8.00 | 1.254 | 25.38 | 1.841 | 0.146 | 9.209 | 9.17 | 1.10e+00 | 1.02e-14 |
| 0.500 | 10.00 | 1.163 | 16.30 | 1.808 | 0.164 | 8.721 | 8.66 | 1.10e+00 | 1.33e-15 |
| 0.600 | 12.00 | 1.095 | 9.48 | 1.594 | 0.185 | 8.050 | 8.00 | 1.10e+00 | 3.77e-15 |
| 0.707 | 14.14 | 1.043 | 4.33 | 1.596 | 0.215 | 7.078 | 7.07 | 1.11e+00 | 2.11e-14 |
| 0.800 | 16.00 | 1.015 | 1.52 | 1.376 | 0.247 | 6.016 | 6.00 | 1.11e+00 | 3.77e-15 |
| 0.900 | 18.00 | 1.002 | 0.15 | 1.470 | 0.288 | 4.359 | 4.36 | 1.12e+00 | 4.66e-15 |
| 1.000 | 20.00 | 1.000 | 0.00 | 1.583 | 0.336 | - | 0.00 | 1.13e+00 | 1.39e-14 |
| 1.200 | 24.00 | 1.000 | 0.00 | 1.792 | 0.437 | - | 0.00 | 1.14e+00 | 2.71e-14 |
| 1.500 | 30.00 | 1.000 | 0.00 | 2.065 | 0.586 | - | 0.00 | 1.17e+00 | 4.04e-14 |

## 4. Key Observations & Theory vs Simulation
- Increasing Gc(s) gain results in faster response and less steady-state error.
- Adding integrator (I or PI) eliminates steady-state error but may introduce oscillation/high-order effects.
- Closed-loop is generally fast and robust but may result in overshoot or oscillation if excessively high gain.
- **Theory vs Simulation**:
    - Theoretical overshoot: $\text{OS} (\%) = 100\cdot \exp(-\zeta \pi/\sqrt{1-\zeta^2})$
    - Damped natural frequency: $\omega_d = \omega_n \sqrt{1-\zeta^2}$
    - Figure 2(b) and (a) verify above equations.
- Simulations highly consistent with theory; numerical errors most visible at high damping.
- All physical parameters (B, Kss, etc.) are tabulated for traceability.
