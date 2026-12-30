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

## 4. Mathematical Modelling

### 4.1 DC Motor Governing Equations

The DC motor is modelled using its electrical and mechanical characteristics.

**Electrical equation:**

\[
V_a(t)=L_a\frac{di_a(t)}{dt}
+R_ai_a(t)+K_b\omega(t)
\]

**Mechanical equation:**

\[
J\frac{d\omega(t)}{dt}+b\omega(t)
=K_ti_a(t)-T_L(t)
\]

**Angular position relationship:**

\[
\frac{d\theta(t)}{dt}=\omega(t)
\]

Where:

| Symbol | Description | SI Unit |
|---|---|---|
| \(V_a\) | Armature voltage | V |
| \(i_a\) | Armature current | A |
| \(L_a\) | Armature inductance | H |
| \(R_a\) | Armature resistance | Ω |
| \(K_b\) | Back EMF constant | V·s/rad |
| \(K_t\) | Motor torque constant | N·m/A |
| \(J\) | Equivalent rotational inertia | kg·m² |
| \(b\) | Viscous friction coefficient | N·m·s/rad |
| \(\omega\) | Angular velocity | rad/s |
| \(\theta\) | Angular position | rad |
| \(T_L\) | Load torque | N·m |

For the transfer-function derivation, zero initial conditions and negligible load torque are assumed.

### 4.2 Transfer Function Derivation

Applying the Laplace transform to the governing equations:

\[
V_a(s)=(L_as+R_a)I_a(s)+K_b\Omega(s)
\]

\[
(Js+b)\Omega(s)=K_tI_a(s)
\]

Since:

\[
\Omega(s)=s\Theta(s)
\]

The mechanical equation becomes:

\[
(Js+b)s\Theta(s)=K_tI_a(s)
\]

Rearranging:

\[
I_a(s)=\frac{(Js+b)s\Theta(s)}{K_t}
\]

Substituting into the electrical equation:

\[
V_a(s)=
(L_as+R_a)
\frac{(Js+b)s\Theta(s)}{K_t}
+K_bs\Theta(s)
\]

Taking \(\Theta(s)/V_a(s)\):

**DC motor voltage-to-position transfer function:**

\[
\boxed{
G_m(s)=\frac{\Theta(s)}{V_a(s)}
=
\frac{K_t}
{s[(L_as+R_a)(Js+b)+K_tK_b]}
}
\]

### 4.3 Numerical Transfer Function

Using the parameter values specified for the MATLAB model, the transfer function is:

\[
G_m(s)=
\frac{0.01}
{0.005s^3+0.06s^2+0.1001s}
\]

Dividing the numerator and denominator by 0.005:

\[
\boxed{
G_m(s)=
\frac{2}{s^3+12s^2+20.02s}
}
\]

This represents the voltage-to-angular-position dynamics of the modelled DC motor.

### 4.4 LDR Sensor Model

The LDR sensor arrangement produces a differential measurement based on the illumination received by the two sensors.

Near the balanced illumination operating point, the sensor relationship is approximated by:

\[
\boxed{
\Delta d\approx-K_s\Delta\theta
}
\]

Where:

- \(\Delta d\) = Change in LDR difference.
- \(K_s\) = Local sensor sensitivity.
- \(\Delta\theta\) = Change in panel angular position.

This is a local linear approximation rather than a general LDR characteristic.

### 4.5 Motor Driver Model

The motor driver is approximated by a proportional relationship:

\[
\boxed{
V_a=K_aU
}
\]

Where:

- \(V_a\) = Motor armature voltage.
- \(K_a\) = Equivalent motor-driver gain.
- \(U\) = Applied control signal.

Combining the motor and sensor models:

\[
G_p(s)=\frac{\Delta D(s)}{U(s)}
\]

\[
\boxed{
G_p(s)\approx-K_sK_aG_m(s)
}
\]

The negative sign represents the stated local LDR sensor relationship. The actual polarity must be verified against the physical motor wiring and sensor arrangement.

*Implementation note: The supplied MATLAB script uses a positive plant definition, \(G_p=K_sK_aG_m\). This differs from the negative sensor relationship described above. The correct sign convention must be established from the actual wiring before treating the two representations as equivalent.*

### 4.6 State-Space Representation

The DC motor can also be represented using a state-space model.

Define the state vector:

\[
x=
\begin{bmatrix}
i_a\\
\omega\\
\theta
\end{bmatrix}
\]

The input is:

\[
u=V_a
\]

The general state-space equations are:

\[
\boxed{
\dot{x}=Ax+Bu
}
\]

\[
\boxed{
y=Cx+Du
}
\]

The system matrices are:

\[
A=
\begin{bmatrix}
-\frac{R_a}{L_a}&-\frac{K_b}{L_a}&0\\
\frac{K_t}{J}&-\frac{b}{J}&0\\
0&1&0
\end{bmatrix}
\]

\[
B=
\begin{bmatrix}
\frac{1}{L_a}\\
0\\
0
\end{bmatrix}
\]

\[
C=
\begin{bmatrix}
0&0&1
\end{bmatrix}
\]

\[
D=0
\]

For the simulation parameters:

\[
\boxed{
A=
\begin{bmatrix}
-2&-0.02&0\\
1&-10&0\\
0&1&0
\end{bmatrix}
}
\]

\[
\boxed{
B=
\begin{bmatrix}
2\\
0\\
0
\end{bmatrix}
}
\]

\[
C=
\begin{bmatrix}
0&0&1
\end{bmatrix},
\qquad D=0
\]

The output represents the motor's angular position.

## 5. PID Controller Design

### 5.1 Continuous-Time PID Controller

The continuous-time PID controller consists of proportional, integral, and derivative actions.

Its control equation is:

\[
u(t)=K_pe(t)+K_i\int_0^t e(\tau)d\tau
+K_d\frac{de(t)}{dt}
\]

Where:

- \(K_p\) = Proportional gain.
- \(K_i\) = Integral gain.
- \(K_d\) = Derivative gain.
- \(e(t)\) = Tracking error.
- \(u(t)\) = Controller output.

Taking the Laplace transform:

\[
\boxed{
C(s)=K_p+\frac{K_i}{s}+K_ds
}
\]

The proportional term responds to the current error, the integral term accumulates past error, and the derivative term responds to the rate of change of error.

### 5.2 Simulated PID Controller

The MATLAB/Simulink model uses the following PID gains:

| Parameter | Value |
|---|---:|
| \(K_p\) | 0.8870 |
| \(K_i\) | 0.00475 |
| \(K_d\) | 0.4744 |

The simulation also uses a derivative filter.

These gains belong to the continuous-time simulation and are separate from the gains used in the physical Arduino implementation.

### 5.3 Discrete-Time PID Controller

The physical prototype implements PID control using discrete-time calculations on the Arduino Uno.

The tracking error is:

\[
e[k]=r[k]-y[k]
\]

The integral component is:

\[
I[k]=I[k-1]+e[k]T_s
\]

The derivative component is:

\[
D[k]=\frac{e[k]-e[k-1]}{T_s}
\]

The discrete PID output is:

\[
\boxed{
u[k]=K_pe[k]+K_iI[k]+K_dD[k]
}
\]

Where \(T_s\) is the sampling interval.

The physical implementation uses:

| Parameter | Value |
|---|---:|
| \(K_p\) | 0.20 |
| \(K_i\) | 0.001 |
| \(K_d\) | 0.01 |
| Sampling interval | 1 s |
| Integral limit | ±200 |

The calculated PID output determines the bounded motor-pulse duration.

The firmware also incorporates:

- Integral clamping.
- Motor-pulse duration limits of 50–80 ms.
- Upward and downward PWM settings of 160 and 45, respectively.
- A start threshold of 60 ADC counts.
- A stop threshold of 25 ADC counts.
- Direction selection based on the signed sensor error.

The physical implementation therefore combines discrete PID calculations with threshold-based activation and pulse-based motor control.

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
│   ├── MATLAB/
│   ├── Simulink/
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

## 13. Project Contributors

- Withanage M.P.A. (IT24103479)
- Kasthuri K.A.D.S. (IT2420068)
- Obeysekara R.A.T.P. (IT24610806)
- Gunasekara K.T.W. (IT24101346)

**Course:** IE3034 – Control Systems Engineering  
**Institution:** Sri Lanka Institute of Information Technology (SLIIT)

---

*This project demonstrates the application of classical control-system modelling, PID controller design, MATLAB/Simulink analysis, and embedded control implementation in a physical solar tracking system.*
