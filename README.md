# PID-Based Single-Axis Solar Tracking System

**Project:** IE3034 Control Systems Engineering, Year 3 Semester 1 (2026)<br>
**Project period:** September–October 2026<br>
**System:** Single-axis solar tracker with LDR feedback and pulse-based PID motor control

## Overview

This group project developed and evaluated a laboratory-scale single-axis solar tracker. Two light-dependent resistors (LDRs), mounted on opposite sides of a divider, measure relative illumination. An Arduino Uno reads the sensors, computes their difference, and drives a CH-N20-3 geared DC motor through an L298N H-bridge. The report describes a discrete PID calculation whose output sets a bounded motor-pulse duration; direction is selected from the signed LDR error, with hysteresis to avoid repeated small corrections.

The report also develops a continuous-time DC motor position model and presents MATLAB/Simulink plots and numerical results. Those simulation results are reported separately from the physical prototype observations. The original Arduino firmware, MATLAB script, Simulink model, and final report PDF are now included; raw experimental measurement logs were not supplied.

> **Source note:** The editable ODT whose metadata and title identify it as a report template is retained unchanged at [`documentation/project-report.odt`](documentation/project-report.odt). Its body contains project-specific details alongside unresolved template text, inconsistent descriptions, and results that the report itself says need verification; the documentation calls out those conflicts rather than treating every draft statement as confirmed.

## Objectives

- Model the DC motor and single-axis panel dynamics with transfer-function and state-space representations.
- Analyse open-loop and closed-loop response in MATLAB/Simulink and investigate PID control.
- Build a sensor-feedback solar tracker using two LDRs and a geared motor.
- Implement and observe a microcontroller PID controller under controlled light-source conditions.
- Compare simulation and prototype observations while recognizing that the simulation reports angle and the prototype dashboard records LDR difference in ADC counts.

## System architecture

The detailed implementation described in the hardware and controller chapters uses LDR difference as the feedback signal. The rotary encoder is attached and was read during preliminary checks, but the final described PID loop does not consume encoder counts. The target is a selected LDR difference, normally zero; the error sign selects direction and PID output magnitude determines pulse length.

![Report figure: implemented LDR feedback architecture](documentation/figures/implemented-feedback-architecture.png)

The source also contains an electrical schematic in [`hardware/circuit-diagrams/system-circuit-schematic.png`](hardware/circuit-diagrams/system-circuit-schematic.png), plus extracted prototype and dashboard images in [`hardware/prototype-photos/`](hardware/prototype-photos/). The report’s schematic shows encoder connections, but that does not mean encoder feedback was active in the final described controller.

## Mathematical model

The report models a DC motor and equivalent rotating load. The input is armature voltage $V_a$, current $i_a$, angular velocity $\omega$, angular position $\theta$, and load torque $T_L$.

The armature circuit equation accounts for resistance, inductance, and back EMF:

$$
V_a(t)=L_a\frac{di_a}{dt}+R_a i_a+K_b\omega
$$

The rotational equation balances inertia, viscous friction, motor torque, and load torque:

$$
J\frac{d\omega}{dt}+b\omega=K_t i_a-T_L
$$

Angular velocity is the time derivative of position:

$$
\frac{d\theta}{dt}=\omega
$$

The plant derivation assumes zero initial conditions and neglects load torque. The LDR relationship is a local approximation near balanced illumination, not a general sensor law. Full derivations and assumptions are in [mathematical-model/](mathematical-model/) and [documentation/design-notes.md](documentation/design-notes.md).

### Transfer function

For the transfer-function derivation, set $T_L=0$ and use zero initial conditions. Taking Laplace transforms gives the electrical and mechanical equations:

$$
\begin{aligned}
V_a(s) &= (L_a s+R_a)I_a(s)+K_b\Omega(s), \\
(Js+b)\Omega(s) &= K_t I_a(s), \\
\Omega(s) &= s\Theta(s).
\end{aligned}
$$

Solve the mechanical equation for armature current:

$$
I_a(s)=\frac{Js+b}{K_t}\Omega(s)
$$

Substitute this expression into the electrical equation and collect the terms in $\Omega(s)$:

$$
\begin{aligned}
V_a(s)
&=(L_a s+R_a)\frac{Js+b}{K_t}\Omega(s)+K_b\Omega(s) \\
&=\frac{(L_a s+R_a)(Js+b)+K_tK_b}{K_t}\Omega(s).
\end{aligned}
$$

Since $\Theta(s)=\Omega(s)/s$, the voltage-to-position transfer function is:

$$
\boxed{
G_m(s)=\frac{\Theta(s)}{V_a(s)}
=\frac{K_t}{s\left[(L_a s+R_a)(Js+b)+K_tK_b\right]}
}
$$

### Numerical transfer function

Substituting the parameter values listed for the MATLAB model in the report gives:

$$
G_m(s)=\frac{0.01}{0.005s^3+0.06s^2+0.1001s}
$$

Therefore, the simplified numerical transfer function is:

$$
\boxed{G_m(s)=\frac{2}{s^3+12s^2+20.02s}}
$$

The report’s local LDR approximation is $\Delta d\approx-K_s\Delta\theta$, and its motor-driver approximation is $V_a=K_aU$. Thus the ODT’s local command-to-LDR plant is:

$$
\boxed{G_{p,\mathrm{ODT}}(s)\approx-K_sK_aG_m(s)}
$$

The supplied MATLAB script instead defines a positive plant:

$$
\boxed{G_{p,\mathrm{MATLAB}}(s)=K_sK_aG_m(s)}
$$

This preserves the documented polarity inconsistency: the ODT gives a negative local LDR relationship, while the MATLAB plant definition is positive. Sensor and motor polarity must be checked against the physical wiring before choosing the sign convention. The numerical form and parameter provenance are documented in [mathematical-model/transfer-function/dc-motor-transfer-function.md](mathematical-model/transfer-function/dc-motor-transfer-function.md).

### LDR sensor mathematical model

Near balanced illumination, the report defines the LDR difference as:

$$
d=L_{\mathrm{top}}-L_{\mathrm{bottom}}
$$

Its stated local ODT relationship has negative polarity:

$$
\boxed{\Delta d\approx-K_s\Delta\theta}
$$

The supplied MATLAB script uses a positive sensor/plant convention, as shown above. This is an unresolved difference in the documented model conventions; no polarity correction is inferred here.

### Motor driver model

The report approximates the motor-driver output voltage as proportional to the control input:

$$
\boxed{V_a=K_aU,\qquad K_a=12}
$$

Combining this driver approximation with the motor and sensor models gives the negative ODT command-to-LDR plant and the positive MATLAB plant shown in the numerical transfer-function section.

### State-space representation

Using $x=[i_a,\ \omega,\ \theta]^T$ and input $u=V_a$, write the model as:

$$
\begin{aligned}
\dot{x} &= Ax+Bu, \\
y &= Cx+Du,
\end{aligned}
$$

where the parameterized matrices are:

$$
\begin{aligned}
A &=
\begin{bmatrix}
-\frac{R_a}{L_a} & -\frac{K_b}{L_a} & 0 \\
\frac{K_t}{J} & -\frac{b}{J} & 0 \\
0 & 1 & 0
\end{bmatrix},
&
B &=
\begin{bmatrix}
\frac{1}{L_a} \\
0 \\
0
\end{bmatrix}, \\
C &=
\begin{bmatrix}
0 & 0 & 1
\end{bmatrix},
&
D &=0.
\end{aligned}
$$

For the report’s stated simulation parameters, the matrices are:

$$
\begin{aligned}
A &=
\begin{bmatrix}
-2 & -0.02 & 0 \\
1 & -10 & 0 \\
0 & 1 & 0
\end{bmatrix},
&
B &=
\begin{bmatrix}
2 \\
0 \\
0
\end{bmatrix}, \\
C &=
\begin{bmatrix}
0 & 0 & 1
\end{bmatrix},
&
D &=0.
\end{aligned}
$$

The state is theoretical: the report says the final Arduino program does not use the encoder as angle feedback. See [mathematical-model/state-space/dc-motor-state-space.md](mathematical-model/state-space/dc-motor-state-space.md).

## PID controller

The report gives two distinct configurations:

| Context | Kp | Ki | Kd | Meaning |
|---|---:|---:|---:|---|
| MATLAB/Simulink section | 0.8870 | 0.00475 | 0.4744 | Continuous-time simulated controller; report says a derivative filter was used. |
| Physical controller section | 0.20 | 0.001 | 0.01 | Manually adjusted discrete controller for LDR difference and bounded motor pulses. |

### Continuous-time PID controller

The simulation controller is the continuous-time PID configuration. Its ideal parallel form is:

$$
\boxed{
C_{\mathrm{sim}}(s)=K_p+\frac{K_i}{s}+K_d s
}
$$

The simulation gains are $K_p=0.8870$, $K_i=0.00475$, and $K_d=0.4744$. The report says a derivative filter was used. These gains describe the MATLAB/Simulink configuration and are distinct from the physical firmware gains.

### Discrete-time PID controller

The physical firmware computes its error from the difference between the top and bottom LDR readings. With a sampling interval of $T_s=1\,\mathrm{s}$:

$$
e[k]=L_{\mathrm{top}}[k]-L_{\mathrm{bottom}}[k]
$$

The accumulated error is clamped to the documented integral limits:

$$
I[k]=\operatorname{clamp}\!\left(I[k-1]+e[k]T_s,\,-200,\,200\right)
$$

The discrete derivative term is:

$$
D[k]=\frac{e[k]-e[k-1]}{T_s}
$$

The physical controller combines these terms using its separate firmware gains:

$$
\boxed{
u[k]=K_p e[k]+K_i I[k]+K_d D[k],
\qquad
K_p=0.20,\quad K_i=0.001,\quad K_d=0.01
}
$$

The supplied physical firmware uses a 1 s update interval, integral clamp of ±200, pulse duration 50–80 ms, upward/downward PWM 160/45, start/stop thresholds of 60/25 ADC counts, and gains 0.20/0.001/0.01. This resolves some values in the report: the report has conflicting start thresholds and lists upward PWM 220 in one section. Its error conventions also differ between physical and simulation descriptions. See the [firmware notes](firmware/solar_tracker/README.md) and [mathematical-model/system-parameters/model-parameters.md](mathematical-model/system-parameters/model-parameters.md).

## MATLAB/Simulink simulation

The supplied MATLAB script uses MATLAB and Control System Toolbox and performs pole-zero, open-loop, closed-loop, root-locus, Bode-margin, LDR-error, panel-angle, encoder, and P/PI/PID analyses. The companion Simulink model was saved in R2021a format. See [`simulation/README.md`](simulation/README.md). Selected report figures are preserved under [`simulation/results/`](simulation/results/).

The report-reported 30° simulation metrics are:

| Metric | Reported simulation value |
|---|---:|
| Rise time | 0.309 s |
| Settling time | 0.794 s |
| Peak overshoot | 3.855% |
| Peak angle | 31.157° |
| Final angle | 30.034° |
| Steady-state angular error | 0.034° |

These are values stated in the ODT report, not results independently reproduced from the supplied MATLAB script or Simulink model. The report elsewhere says numerical validation is still required, and no raw simulation data were supplied. See [`simulation/results/results-summary.md`](simulation/results/results-summary.md).

## Hardware implementation

The detailed hardware description identifies an Arduino Uno, L298N driver, CH-N20-3 geared DC motor with integrated encoder, two LDRs, 10 kΩ divider resistors, and a small 5 V solar module on a single-axis support. A two-cell lithium battery pack is described as feeding a buck converter adjusted to about 6 V for the motor driver; preliminary Arduino power is described as USB. The report includes a circuit schematic and photographs.

![Report figure: complete physical prototype](hardware/prototype-photos/physical-prototype.jpg)

![Report figure: LDR sensor placement](hardware/prototype-photos/ldr-sensor-placement.jpg)

The full component notes, pin assignments, and report inconsistencies are in [`hardware/components.md`](hardware/components.md). The report’s battery capacity is inconsistent with the cell labels visible in its prototype photograph, so no battery capacity is asserted here.

## Prototype observations

The report describes functional checks of LDR acquisition, bidirectional motor operation, serial dashboard communication, and pulse-based PID operation. Its identified 0-to-40 ADC-count reference change is below the reported 60-count start threshold, so it did not initiate a motor correction from the stated inactive condition. Dashboard metrics for that step are explicitly provisional: 0.40 s rise time, 0.00 s settling time under a ±25-count band, 0.83 ADC-count steady-state error, and an overshoot estimate whose displayed value is disputed in the report. These are not angular-position measurements and do not validate the simulated 30° response.

![Report screenshot: recorded LDR response](simulation/results/experimental-ldr-reference-response.png)

## Running the project

The Arduino source is in [`firmware/solar_tracker/solar_tracker.ino`](firmware/solar_tracker/solar_tracker.ino); setup and controller details are in its [firmware README](firmware/solar_tracker/README.md). MATLAB and Simulink files are in [`simulation/`](simulation/README.md). The supplied final report PDF is [`documentation/project-report.pdf`](documentation/project-report.pdf), and the editable ODT is retained unchanged as [`documentation/project-report.odt`](documentation/project-report.odt). No dashboard source or raw CSV measurements were supplied.

## Repository structure

```text
mathematical-model/  transfer function, state-space model, and parameter record
simulation/          MATLAB/Simulink locations and report-extracted results
hardware/            component record, schematic, and prototype/dashboard images
firmware/             original Arduino sketch and implementation notes
documentation/        source reports, design notes, figure index, and architecture figure
README.md
LICENSE
```

## Report contributors

As listed on the supplied report cover: Withanage M.P.A. (IT24103479), Kasthuri K.A.D.S. (IT2420068), Obeysekara R.A.T.P. (IT24610806), and Gunasekara K.T.W. (IT24101346).

## Source report and figure references

The final report PDF is [`documentation/project-report.pdf`](documentation/project-report.pdf), and the editable ODT is [`documentation/project-report.odt`](documentation/project-report.odt). Extracted figure locations are identified by report chapter and caption in [`documentation/figure-index.md`](documentation/figure-index.md); the ODT does not provide stable PDF page numbers.
