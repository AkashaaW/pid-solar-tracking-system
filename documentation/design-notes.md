# Design notes

## Source and evidence quality

The editable ODT named `IE3034_PID_Control_System_Report_Template.odt` has internal metadata that identifies it as a report template. Its body includes substantive project descriptions alongside unresolved template instructions and inconsistent draft passages. The original is retained unchanged at [`project-report.odt`](project-report.odt). Repository notes distinguish detailed implementation claims from generic or contradictory content.

The ODT was initially accompanied by no MATLAB `.m` files, Simulink `.slx` files, Arduino source, Python dashboard source, raw CSV logs, or separate PDF report. The separately supplied MATLAB script, Simulink model, Arduino firmware text, and final report PDF are now preserved in this repository. No dashboard source or raw CSV logs were supplied.

## Intended system and implemented feedback

The physical system described in the detailed controller/hardware chapters has two LDRs on opposite sides of a divider, an Arduino Uno, L298N motor driver, CH-N20-3 geared DC motor, panel support, and encoder. The LDR difference is computed as

\[
d=L_{top}-L_{bottom}.
\]

The normal light-balance reference is zero. The detailed implementation uses a discrete PID calculation on LDR difference; the sign of the error selects direction, and output magnitude maps to a short motor-on pulse. The motor is stopped between pulses. Hysteresis and direction-specific PWM are used to reduce repeated motion and accommodate asymmetric movement.

The encoder is physically installed and connected in the schematic. The report says it was checked during preliminary tests, but it also says encoder counts were absent from final telemetry and not read by the final described LDR-feedback controller. Thus the theoretical angle model and encoder monitoring should not be presented as active closed-loop angular-position feedback.

## Mathematical model

The motor model uses armature electrical dynamics, rotational mechanical dynamics, and the position/velocity relation. The transfer function is derived from voltage to panel angle with zero initial conditions and load torque neglected. A local LDR sensitivity approximation maps small angle changes to changes in sensor difference. Full equations and the algebraically derived numerical model are in [`../mathematical-model/transfer-function/dc-motor-transfer-function.md`](../mathematical-model/transfer-function/dc-motor-transfer-function.md); state definitions and matrices are in [`../mathematical-model/state-space/dc-motor-state-space.md`](../mathematical-model/state-space/dc-motor-state-space.md).

The numerical motor parameters are listed in the report’s simulation section but are not supported by a datasheet or identification procedure in the supplied material. They are documented as simulation values, not verified physical motor constants. Linearization, constant parameters, ideal driver gain, and local sensor linearity are assumptions. Backlash, static friction, saturation, dead zones, sensor noise, and switching pulses are not fully represented.

## Controller details and report conflicts

The supplied simulation script gives gains (0.8870, 0.00475, 0.4744) and a filtered PID model with `Tf=0.02`. The supplied physical firmware gives gains (0.20, 0.001, 0.01), a 1 s update interval, integral clamp ±200, 50–80 ms motor pulses, and upward/downward PWM values 160/45. The report text gives 220/45 in one passage; the source value is used to describe the implementation.

The report is inconsistent about the start threshold: 50 ADC counts in Chapter 8, 60 in later experimental chapters. The supplied firmware resolves the implemented threshold as 60 counts and stop threshold as 25. It uses `topValue - bottomValue` and selects direction from that sign. The MATLAB script instead defines simulation error as reference minus output and uses a positive sensor gain. These differences are recorded rather than merged into one sign convention.

The detailed hardware implementation uses Arduino Uno, while some passages and the conclusion mention ESP32. Arduino Uno is recorded as the detailed implementation; the ESP32 claims are noted as draft conflicts, not merged into the architecture.

## Simulation and experimental interpretation

The report says MATLAB/Simulink with Control System Toolbox was used and provides response plots and performance values. The original script and model are now in [`../simulation/`](../simulation/README.md), but the report-stated values have not been independently reproduced by running the model. Raw experimental output remains unavailable.

The dashboard test uses LDR difference in ADC counts, not angle in degrees. The reported 0-to-40 count setpoint step was below the later-described 60-count activation threshold and did not initiate a motor pulse from the inactive state. The dashboard’s 0.40 s rise time, 0.00 s settling time, and 0.83-count steady-state error are explicitly provisional; the overshoot estimate is disputed in the report. These are not physical angular tracking metrics and should not be compared numerically with the 30° simulated position response.

The report describes functional checks of sensing, bidirectional actuation, serial monitoring, and controller operation. It does not provide enough source data to verify angular-position accuracy, a timed disturbance-recovery result, or statistical repeatability.

## Source figure handling

Figures and photos were extracted byte-for-byte from the supplied ODT’s embedded media. No technical image was redrawn or edited. Figure captions and report sections are listed in [`figure-index.md`](figure-index.md). Stable page numbers are unavailable because the attachment is ODT, not a paginated PDF; section and figure references are used instead.
