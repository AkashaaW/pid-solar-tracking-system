# Model and controller parameter record

Values below are transcribed from the supplied ODT report. “Reported” does not mean independently verified against source code, datasheets, or raw measurements.

## MATLAB/Simulink model

| Parameter | Symbol | Reported value | Unit / note |
|---|---|---:|---|
| Armature resistance | (R_a) | 1.0 | Ω |
| Armature inductance | (L_a) | 0.5 | H |
| Torque constant | (K_t) | 0.01 | N·m/A |
| Back-EMF constant | (K_b) | 0.01 | V·s/rad |
| Equivalent inertia | (J) | 0.01 | kg·m² |
| Viscous friction | (b) | 0.10 | N·m·s/rad |
| Motor-driver gain | (K_a) | 12 | Model gain from command to voltage |
| Local LDR sensitivity | (K_s) | 4 | Model gain; units not made consistent in the report |
| Simulated PID gains | (K_p,K_i,K_d) | 0.8870, 0.00475, 0.4744 | Report’s continuous-time simulation section |
| Simulation duration | — | 40 | s |
| Solver | — | ode45 | Report wording: “ode45 solver” |
| Simulated position reference | — | 30 | degrees for reported metrics |

The report does not establish these motor parameters through measurement or a cited motor datasheet. The “360 counts/revolution” encoder resolution appears as a simulation assumption; the physical encoder’s verified resolution is not supplied.

## Physical controller described in the implementation chapters

| Setting | Reported value | Note |
|---|---:|---|
| Controller | Discrete PID on LDR difference | Error convention in implementation text: (e=y-r), (y=L_{top}-L_{bottom}) |
| PID gains | (K_p=0.20, K_i=0.001, K_d=0.01) | Manually adjusted operating values |
| Initial gains | (0.10, 0.001, 0.01) | Starting configuration |
| PID sample interval | 1000 ms (1 Hz) | Physical implementation description |
| Integral clamp | −200 to +200 | Controller units; reset on state/configuration changes |
| Motor pulse duration | 50–80 ms | Motor stopped between pulses |
| PWM, upward / downward | 160 / 45 | Exact values in supplied `firmware.txt`; report text says 220 / 45 in one passage |
| Stop threshold | 25 | ADC counts |
| Start threshold | 60 | Supplied firmware uses 60; report Section 8 says 50, while later sections say 60 |
| Serial link | 115200 baud | USB to local Python dashboard |
| Encoder use | Not used in final described PID feedback | Report says encoder was attached and checked during preliminary tests |
| Derivative filtering | None in supplied firmware description | Simulation section separately mentions a derivative filter |

The supplied firmware confirms that motor direction follows the sign of LDR error, PID output magnitude maps to pulse duration, and an output below 15 stops the motor. It uses `error = topValue - bottomValue`, and positive error calls `moveDown`. The firmware source is preserved at [`../../firmware/solar_tracker/solar_tracker.ino`](../../firmware/solar_tracker/solar_tracker.ino). The report's conflicting values and sign descriptions are not silently substituted into the source.

## Hardware values and conflicts

- Two 10 kΩ, 1/4 W LDR divider resistors; LDRs read by the Arduino’s 10-bit ADC (0–1023).
- Motor supply described as approximately 6 V from a two-cell nominal 3.7 V lithium pack (nominal 7.4 V) through a buck converter.
- A 5 V, 200 mA, 99 × 69 mm mini solar module is listed.
- The parts table states 5000 mAh cells, while the prototype photograph appears to show cells labeled 1800 mAh. Capacity is unresolved and is not repeated as a confirmed value.
- Hardware prose names Arduino Uno consistently in the detailed implementation, but other report sections and the conclusion mention ESP32. This repository documents Arduino Uno as the detailed implementation and flags ESP32 as a draft conflict.
- The schematic text labels an N20 motor “300 RPM”; the main component table identifies CH-N20-3 without a speed rating. Treat 300 RPM as a drawing label, not a verified specification.
- Power is described as USB during preliminary tests and a proposed separate regulated 5 V rail for battery operation.

## Source

Supplied ODT report, Sections 5, 7–11, and 16. The report contains other candidate gain and threshold values in generic/template passages; this record retains the values in its more specific simulation and implementation descriptions and identifies known conflicts.
