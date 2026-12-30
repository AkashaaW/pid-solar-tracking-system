# PID-Based Single-Axis Solar Tracking System

A microcontroller-based solar tracking system integrating DC motor modelling, PID control, LDR sensor feedback, and MATLAB/Simulink simulation.

## Project Information

| Detail | Description |
|---|---|
| Course | IE3034 – Control Systems Engineering |
| Academic Year | Year 3, Semester 1 (2026) |
| Project Period | September – October 2026 |
| System Type | Single-Axis Solar Tracking |
| Controller | PID Controller |
| Microcontroller | Arduino Uno |
| Motor Driver | L298N H-Bridge |

---

## 1. Project Overview

This project focuses on the design, modelling, simulation, and physical implementation of a PID-based single-axis solar tracking system.

The system uses two Light Dependent Resistors (LDRs), positioned on opposite sides of a physical divider, to detect differences in light intensity. An Arduino Uno processes the sensor readings, calculates the tracking error, and controls a geared DC motor through an L298N motor driver.

The project combines mathematical modelling of DC motor dynamics, continuous-time PID controller analysis, MATLAB/Simulink simulation, and a physical prototype implementing a discrete-time PID controller.

The physical controller uses the LDR difference as its feedback signal, while the simulation investigates the motor's angular position response.

The prototype uses a discrete PID calculation to set a bounded motor-pulse duration. Error sign selects direction, with threshold hysteresis to avoid repeated small corrections.

The supplied Arduino firmware, MATLAB script, Simulink model, final report PDF, and editable ODT are preserved in the repository. Raw experimental measurement logs were not supplied. The editable ODT metadata identifies it as a report template; its body contains project-specific material alongside unresolved template text and contradictory draft statements. See the documentation links below for those source and evidence notes.

## 2. Project Objectives

- Develop mathematical models of DC motor dynamics using transfer-function and state-space representations.
- Analyse open-loop and closed-loop system responses.
- Design and investigate PID control using MATLAB and Simulink.
- Implement a single-axis solar tracking mechanism using LDR sensors and a geared DC motor.
- Develop a microcontroller-based PID controller for sensor-feedback tracking.
- Evaluate the physical prototype and compare its observations with simulation results, accounting for differences in measured variables.

## 3. System Architecture

The implemented system consists of two LDR sensors, an Arduino Uno, an L298N motor driver, and a geared DC motor.

The LDR sensors measure the relative illumination on either side of the divider. Their difference determines the tracking error.

The controller uses the error sign to determine the motor direction and the PID output magnitude to determine the motor activation pulse duration.

The target LDR difference is normally zero, corresponding to balanced illumination.

**Feedback architecture:**

![Implemented LDR feedback architecture](documentation/figures/implemented-feedback-architecture.png)

**Physical prototype:**

![Physical solar tracker prototype](hardware/prototype-photos/physical-prototype.jpg)

**LDR sensor arrangement:**

![LDR sensor placement](hardware/prototype-photos/ldr-sensor-placement.jpg)

*Note: A rotary encoder is attached to the motor and was used during preliminary checks. However, encoder counts are not used as feedback in the final described Arduino PID implementation.*

The report schematic and circuit image are preserved at [the system circuit schematic](hardware/circuit-diagrams/system-circuit-schematic.png). Its encoder connections do not imply that encoder feedback is active in the final described controller.

## 4. Mathematical Modelling

### 4.1 DC Motor Governing Equations

The motor model describes the armature circuit, rotational dynamics, and the relationship between angular velocity and position. The input is armature voltage $V_a$, current $i_a$, angular velocity $\omega$, angular position $\theta$, and load torque $T_L$.

The armature circuit equation includes inductance, resistance, and back EMF:

$$
V_a(t)=L_a\frac{di_a(t)}{dt}+R_a i_a(t)+K_b\omega(t)
$$

The rotational equation balances inertia, viscous friction, motor torque, and load torque:

$$
J\frac{d\omega(t)}{dt}+b\omega(t)=K_t i_a(t)-T_L(t)
$$

Angular position is the integral of angular velocity:

$$
\frac{d\theta(t)}{dt}=\omega(t)
$$

| Symbol | Description | SI unit |
|---|---|---|
| $V_a$ | Armature voltage | V |
| $i_a$ | Armature current | A |
| $L_a$ | Armature inductance | H |
| $R_a$ | Armature resistance | Ω |
| $K_b$ | Back EMF constant | V·s/rad |
| $K_t$ | Motor torque constant | N·m/A |
| $J$ | Equivalent rotational inertia | kg·m² |
| $b$ | Viscous friction coefficient | N·m·s/rad |
| $\omega$ | Angular velocity | rad/s |
| $\theta$ | Angular position | rad |
| $T_L$ | Load torque | N·m |

The transfer-function derivation assumes zero initial conditions and neglects load torque.

### 4.2 Transfer Function Derivation

For $T_L=0$, taking Laplace transforms with zero initial conditions gives:

$$
\begin{aligned}
V_a(s) &= (L_a s+R_a)I_a(s)+K_b\Omega(s), \\
(Js+b)\Omega(s) &= K_t I_a(s), \\
\Omega(s) &= s\Theta(s).
\end{aligned}
$$

Rearranging the mechanical equation gives armature current in terms of angular velocity:

$$
I_a(s)=\frac{Js+b}{K_t}\Omega(s)
$$

Substitute this into the armature equation and collect the terms in $\Omega(s)$:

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

### 4.3 Numerical Transfer Function

The report lists the following parameters for its MATLAB model:

$$
\begin{aligned}
R_a &= 1.0\,\Omega, & L_a &= 0.5\,\mathrm{H}, \\
K_t &= 0.01\,\mathrm{N\,m/A}, & K_b &= 0.01\,\mathrm{V\,s/rad}, \\
J &= 0.01\,\mathrm{kg\,m^2}, & b &= 0.10\,\mathrm{N\,m\,s/rad}.
\end{aligned}
$$

Substitution gives the reported numerical transfer function:

$$
G_m(s)=\frac{0.01}{0.005s^3+0.06s^2+0.1001s}
$$

Dividing numerator and denominator by $0.005$ gives the simplified result:

$$
\boxed{G_m(s)=\frac{2}{s^3+12s^2+20.02s}}
$$

These values are reported for the simulation model; they are not established as identified physical motor parameters.

The transfer-function assumptions and derivation are also documented in [design notes](documentation/design-notes.md) and the [motor transfer-function model](mathematical-model/transfer-function/dc-motor-transfer-function.md). The [state-space notes](mathematical-model/state-space/dc-motor-state-space.md) and [model parameter record](mathematical-model/system-parameters/model-parameters.md) preserve the related source documentation.

### 4.4 LDR Sensor Model

The firmware defines the measured LDR difference as:

$$
d=L_{\mathrm{top}}-L_{\mathrm{bottom}}
$$

Near balanced illumination, the report’s local ODT approximation is:

$$
\boxed{\Delta d\approx-K_s\Delta\theta}
$$

Here, $\Delta d$ is the change in LDR difference, $K_s$ is the local sensor sensitivity, and $\Delta\theta$ is the change in panel angle. This is a local linear approximation, not a general LDR response law.

### 4.5 Motor Driver Model

The motor driver is approximated as a proportional relationship between normalized command $U$ and armature voltage:

$$
\boxed{V_a=K_aU,\qquad K_a=12}
$$

Combining the ODT’s negative local sensor relationship with the motor model gives:

$$
\boxed{G_{p,\mathrm{ODT}}(s)\approx-K_sK_aG_m(s)}
$$

The supplied MATLAB script instead defines a positive sensor/plant relationship:

$$
\boxed{G_{p,\mathrm{MATLAB}}(s)=K_sK_aG_m(s)}
$$

The negative ODT sensor relationship and positive MATLAB plant definition are a documented polarity inconsistency. The correct physical sign depends on sensor placement and motor wiring; it is not resolved here.

### 4.6 State-Space Representation

Using state vector $x=[i_a,\ \omega,\ \theta]^T$ and input $u=V_a$, the model is:

$$
\begin{aligned}
\dot{x} &= Ax+Bu, \\
y &= Cx+Du.
\end{aligned}
$$

The parameterized matrices are:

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

For the reported simulation parameters:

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

The state-space output is motor angular position. In the final described Arduino implementation, encoder counts are not used as angle feedback.

## 5. PID Controller Design

### 5.1 Continuous-Time PID Controller

The continuous-time controller has proportional, integral, and derivative terms. For a general feedback loop, the error is $e(t)=r(t)-y(t)$:

$$
u(t)=K_p e(t)+K_i\int_0^t e(\tau)\,d\tau+K_d\frac{de(t)}{dt}
$$

Its ideal parallel transfer-function form is:

$$
\boxed{C_{\mathrm{sim}}(s)=K_p+\frac{K_i}{s}+K_d s}
$$

The proportional term responds to present error, the integral term accumulates error, and the derivative term responds to the error rate of change.

### 5.2 Simulated PID Controller

The MATLAB/Simulink configuration uses the following continuous-time gains:

| Parameter | Value |
|---|---:|
| $K_p$ | 0.8870 |
| $K_i$ | 0.00475 |
| $K_d$ | 0.4744 |

The supplied MATLAB script uses derivative filter time constant $T_f=0.02\,\mathrm{s}$. These simulation gains and filter settings are separate from the physical Arduino controller.

### 5.3 Discrete-Time PID Controller

The physical firmware samples every $T_s=1\,\mathrm{s}$ and uses signed error $e[k]=L_{\mathrm{top}}[k]-L_{\mathrm{bottom}}[k]$, with zero target:

$$
e[k]=L_{\mathrm{top}}[k]-L_{\mathrm{bottom}}[k]
$$

The integral is accumulated and clamped to the documented limits:

$$
I[k]=\operatorname{clamp}\!\left(I[k-1]+e[k]T_s,\,-200,\,200\right)
$$

The discrete derivative is:

$$
D[k]=\frac{e[k]-e[k-1]}{T_s}
$$

The physical PID output uses its separate gains:

$$
\boxed{
u[k]=K_p e[k]+K_i I[k]+K_d D[k],
\qquad
K_p=0.20,\quad K_i=0.001,\quad K_d=0.01
}
$$

The firmware stops when the output magnitude is below 15. Otherwise, output magnitude maps to a 50–80 ms pulse. Positive error commands down motion at PWM 45; negative error commands up motion at PWM 160. It starts at an absolute error of 60 ADC counts and stops at 25 counts.

The supplied report has conflicting descriptions of the physical error convention and start thresholds, and lists upward PWM 220 in one section. The unchanged firmware uses $L_{\mathrm{top}}-L_{\mathrm{bottom}}$, thresholds 60/25, and PWM 160/45; see the [firmware notes](firmware/solar_tracker/README.md) for the implementation details. These report conflicts remain documented rather than being reconciled by assumption.

## 6. MATLAB and Simulink Simulation

MATLAB and Simulink are used to analyse the mathematical model and investigate the closed-loop system response.

The simulation includes:

- Pole-zero analysis.
- Open-loop response.
- Closed-loop response.
- Root locus analysis.
- Bode plots and stability margins.
- LDR error response.
- Solar panel angular response.
- Encoder-related analysis.
- Comparison of P, PI, and PID controllers.

The Simulink model is saved in MATLAB R2021a format.

The supplied files are the [MATLAB script](simulation/matlab/solar_tracker_new_pid.m), [Simulink model](simulation/simulink/Solar_Tracker_PID_Simulink.slx), and [simulation notes](simulation/README.md). The listed results are report-reported and have not been independently reproduced from those files.

### Reported Simulation Results

The following values are reported for a 30° reference input:

| Performance Metric | Reported Value |
|---|---:|
| Rise Time | 0.309 s |
| Settling Time | 0.794 s |
| Peak Overshoot | 3.855% |
| Peak Angle | 31.157° |
| Final Angle | 30.034° |
| Steady-State Angular Error | 0.034° |

These are values reported in the project document. They have not been independently reproduced from the supplied MATLAB script or Simulink model.

The report values and figure references are summarized in [simulation results](simulation/results/results-summary.md).

Simulation results are based on the mathematical model and should not be interpreted as direct measurements of physical prototype performance.

## 7. Hardware Implementation

The physical prototype consists of the following main components:

| Component | Purpose |
|---|---|
| Arduino Uno | PID calculations and system control |
| L298N H-Bridge | DC motor direction and speed control |
| CH-N20-3 Geared DC Motor | Mechanical panel movement |
| Two LDR Sensors | Relative light-intensity measurement |
| 10 kΩ Resistors | LDR voltage-divider circuits |
| Rotary Encoder | Preliminary motor feedback checks |
| Solar Module | Solar panel representation |
| Lithium Battery Pack | Power supply |
| Buck Converter | Voltage regulation |

The two LDR sensors are positioned on opposite sides of a divider to detect differences in illumination.

The Arduino reads the sensor values and generates motor-control signals through the L298N driver.

The prototype uses a two-cell lithium battery pack and a buck converter adjusted to approximately 6 V for the motor driver. Preliminary Arduino power is supplied through USB.

The report describes a small 5 V solar module. Its battery-capacity text conflicts with the cell labels visible in the prototype photograph, so no battery capacity is asserted. See [hardware component notes](hardware/components.md) and the [prototype and dashboard image folder](hardware/prototype-photos/).

## 8. Prototype Testing and Observations

The physical prototype was evaluated through functional checks involving:

- LDR sensor acquisition.
- Bidirectional motor operation.
- Serial dashboard communication.
- Pulse-based PID operation.

A recorded reference change from 0 to 40 ADC counts was below the reported 60-count start threshold. Therefore, it did not initiate a motor correction from the stated inactive condition.

The dashboard also contains provisional response metrics for this test:

| Metric | Reported Value |
|---|---:|
| Rise Time | 0.40 s |
| Settling Time | 0.00 s |
| Steady-State Error | 0.83 ADC counts |

The settling time was evaluated using a ±25 ADC-count band.

The report’s displayed overshoot estimate for this LDR-count test is disputed. These dashboard values are provisional reported observations, not independently confirmed measurements.

These measurements represent LDR sensor difference in ADC counts, not angular position. They are not directly comparable with the 30° MATLAB/Simulink simulation results.

![Recorded LDR reference response](simulation/results/experimental-ldr-reference-response.png)

## 9. Simulation and Physical Implementation

The project contains two related but distinct control representations.

| Aspect | MATLAB/Simulink | Physical Prototype |
|---|---|---|
| Model | Continuous-time DC motor | Physical geared motor |
| Controller | Continuous-time PID | Discrete-time PID |
| Feedback | Modelled angular position / sensor analysis | LDR difference |
| Output | Simulated angular response | Bounded motor-pulse duration |
| Main purpose | Mathematical analysis | Physical tracking operation |

The simulation investigates the theoretical motor-position response, whereas the prototype uses sensor-based illumination balancing.

Consequently, their response metrics should be interpreted according to their respective measurement units and system configurations.

## 10. Repository Structure

```text
PID-Solar-Tracking-System/
│
├── mathematical-model/
│   ├── transfer-function/
│   ├── state-space/
│   └── system-parameters/
│
├── simulation/
│   ├── matlab/
│   ├── simulink/
│   └── results/
│
├── hardware/
│   ├── circuit-diagrams/
│   ├── prototype-photos/
│   └── components.md
│
├── firmware/
│   └── solar_tracker/
│       ├── solar_tracker.ino
│       └── README.md
│
├── documentation/
│   ├── project-report.pdf
│   ├── project-report.odt
│   ├── design-notes.md
│   ├── figure-index.md
│   └── figures/
│
├── README.md
└── LICENSE
```

## 11. Running the Project

### Arduino Firmware

1. Open `firmware/solar_tracker/solar_tracker.ino` in Arduino IDE.
2. Connect the Arduino Uno.
3. Verify the sensor and motor-driver connections.
4. Upload the firmware.
5. Monitor the LDR readings and controller behaviour.

Refer to `firmware/solar_tracker/README.md` for implementation details.

### MATLAB and Simulink

1. Open the `simulation/` directory.
2. Launch the supplied MATLAB script.
3. Ensure MATLAB Control System Toolbox is available.
4. Open the supplied Simulink model using MATLAB R2021a or a compatible version.
5. Run the simulations and inspect the generated response plots.

Refer to `simulation/README.md` for additional details.

## 12. Limitations and Assumptions

- The DC motor mathematical model assumes zero initial conditions.
- Load torque is neglected in the derived transfer function.
- The LDR relationship is a local linear approximation around balanced illumination.
- The final physical PID implementation does not use encoder counts as feedback.
- The physical prototype and simulation use different feedback representations.
- The reported simulation results have not been independently reproduced.
- Raw experimental CSV measurement logs and dashboard source code were not supplied.
- The editable ODT is retained unchanged; its template text and internal inconsistencies are documented rather than treated as verified project results.
- The original report PDF and editable ODT are available as [PDF](documentation/project-report.pdf) and [ODT](documentation/project-report.odt); extracted figure captions and locations are in the [figure index](documentation/figure-index.md).
- Simulation figures and the reported results summary are under [simulation results](simulation/results/).

## 13. Project Contributors

- Withanage M.P.A. (IT24103479)
- Kasthuri K.A.D.S. (IT2420068)
- Obeysekara R.A.T.P. (IT24610806)
- Gunasekara K.T.W. (IT24101346)

**Course:** IE3034 – Control Systems Engineering<br>
**Institution:** Sri Lanka Institute of Information Technology (SLIIT)

---

*This project demonstrates the application of classical control-system modelling, PID controller design, MATLAB/Simulink analysis, and embedded control implementation in a physical solar tracking system.*
