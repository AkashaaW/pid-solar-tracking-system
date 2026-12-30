# Simulation and prototype results in the supplied report

This record separates the continuous-time MATLAB/Simulink results reported in Chapter 7 from the physical prototype dashboard observations in Chapters 10–12. The report says source files were distributed separately; the MATLAB script and Simulink model are now preserved under [`../matlab/`](../matlab/) and [`../simulink/`](../simulink/). Raw experimental data remain unavailable, and the report marks several numerical claims for verification.

## Report-reported MATLAB/Simulink result

For a 30° panel-position reference, Chapter 7 reports:

| Metric | Reported value |
|---|---:|
| PID gains (K_p,K_i,K_d) | 0.8870, 0.00475, 0.4744 |
| Rise time | 0.309 s |
| Settling time | 0.794 s |
| Peak overshoot | 3.855% |
| Peak angle | 31.157° |
| Final angle | 30.034° |
| Steady-state error | 0.034° |

The report presents these as simulation values and states that the closed-loop model is stable. It also later says the numerical results and model validation still need confirmation. The supplied MATLAB source computes performance values, but it has not been run here; these remain report claims, not independently reproduced results.

![Report Figure 7.5: closed-loop PID response](closed-loop-pid-response.png)

![Report Figure 7.14: controller comparison](controller-comparison.png)

Other extracted simulation figures are indexed in [`../../documentation/figure-index.md`](../../documentation/figure-index.md).

## Physical prototype dashboard observation

The report describes an LDR-difference reference change from 0 to 40 ADC counts. The later test sections say the difference did not cross the 60-count start threshold from the inactive condition, so a motor pulse was not initiated for that change. Dashboard statistics are therefore not a validated motor transient:

| Dashboard field | Reported display | Qualification in report |
|---|---:|---|
| Rise time (10–90%) | 0.40 s | Provisional; the output was already near the reference and the loop updates every 1 s |
| Settling time, ±25 ADC band | 0.00 s | Already within the band at the reference change; not evidence of instantaneous motion |
| Steady-state error | 0.83 ADC counts | Dashboard estimate; separate from a displayed snapshot where (y=r=40) |
| Overshoot | 12.5% in later table | Visual estimate; dashboard had displayed 100%, which the report judged inconsistent and not CSV-verified |
| Angular tracking error | Not measured | Final telemetry records LDR difference, not panel angle |

![Report Figure 11.1: recorded LDR reference response](experimental-ldr-reference-response.png)

![Report Figure 11.2: dashboard provisional metrics](experimental-dashboard-metrics.jpg)

The report describes functional checks of sensor acquisition, both motor directions, Arduino-to-dashboard serial communication, and controller operation. It does not provide a time-isolated disturbance test or sufficient repeated-trial data for uncertainty statistics.

## Comparison limit

The simulation output is panel angle in degrees under a continuous-time model. The physical dashboard output is LDR difference in ADC counts under a sampled, pulse-based controller, with different gains and reference conditions. The report says these data do not support direct numerical validation of the simulated angular-position response.
