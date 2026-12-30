# Hardware components

This inventory is based on the supplied ODT report’s detailed hardware chapters and schematic. Values are report-described; no independent datasheets or bill of materials were included.

| Component | Reported model / specification | Quantity | Function and notes |
|---|---|---:|---|
| Microcontroller | Arduino Uno (ATmega328P) | 1 | Reads two LDR dividers and runs the described discrete controller. Detailed implementation chapters identify this board; some other report passages say ESP32, an unresolved conflict. |
| Geared DC motor | CH-N20-3 with integrated rotary encoder | 1 | Rotates panel about elevation axis. Schematic labels an N20 300 RPM motor, but the component table does not give a verified speed rating. |
| Motor driver | L298N dual H-bridge module | 1 | Bidirectional motor drive; D8/D7 to IN1/IN2 and D9 PWM to ENA in the described wiring. |
| Light sensors | LDR | 2 | Mounted above and below the panel with shielding; analog outputs described on A0 and A1. |
| Divider resistors | 10 kΩ, 1/4 W | 2 | One fixed resistor per LDR voltage divider. |
| Solar module | Mini module, 5 V, 200 mA, 99 × 69 mm | 1 | Small panel attached to the rotating support. |
| Motor supply | Two nominal 3.7 V cells in series, buck converter adjusted to about 6 V | 1 pack and converter | Report also describes USB powering the Arduino during preliminary tests; common ground is specified. Battery capacity conflicts: parts table says 5000 mAh, while cells in the photo appear labeled 1800 mAh. |
| Mechanical support | Single-axis elevation stand; report text mentions foam support | 1 | Supports panel and motor coupling; described travel is approximately 90° from initial position. |
| Wiring | Jumper / hookup wires | As used | Signal, power, and common-ground connections. |
| Light source | Torch | — | Used for controlled laboratory illumination tests. |
| Monitoring software | Local Python dashboard; report mentions Flask and USB serial | — | Displays LDR readings, error, PID output and state; source code was not supplied. |

## Report circuit and photos

![Report Figure 9.1: electrical schematic](circuit-diagrams/system-circuit-schematic.png)

The schematic includes encoder wiring on D2/D3. The report says the encoder was checked in preliminary tests, but the final described LDR-difference PID program did not read encoder counts. Refer to [design notes](../documentation/design-notes.md) and [parameter record](../mathematical-model/system-parameters/model-parameters.md) for this distinction.

Original extracted images are retained at their report resolution:

- [LDR sensor placement](prototype-photos/ldr-sensor-placement.jpg)
- [Geared motor and encoder](prototype-photos/geared-motor-with-encoder.png)
- [Physical prototype](prototype-photos/physical-prototype.jpg)
- [Dashboard configuration](prototype-photos/dashboard-configuration.png)
- [Dashboard feedback display](prototype-photos/dashboard-feedback.png)

## Source

Supplied ODT report, Sections 9–11 and Figures 9.1, 9.3, 9.4, and 9.8. The source does not provide verified component datasheets, measured motor constants, or a finalized bill of materials.
