# Arduino firmware

The unchanged firmware supplied as `firmware.txt` is stored as [`solar_tracker.ino`](solar_tracker.ino). It implements the physical tracker controller described in the project material. The code is preserved verbatim; this page documents its behavior without modifying its logic.

## Hardware mapping

| Signal | Arduino pin | Firmware name |
|---|---:|---|
| L298N enable / PWM | D9 | `ENA` |
| L298N direction inputs | D8, D7 | `IN1`, `IN2` |
| Top LDR analog input | A0 | `TOP_LDR` |
| Bottom LDR analog input | A1 | `BOTTOM_LDR` |

Serial runs at 115200 baud. The report and existing hardware record describe the same pin mapping and LDR-difference feedback.

## Controller behavior

The firmware samples every 1000 ms and sets signed error to `topValue - bottomValue`, with a zero target. It starts tracking at an absolute error of 60 ADC counts and stops at 25 counts. PID gains are 0.20, 0.001, and 0.01; the integral is clamped to ±200. An output magnitude below 15 stops the motor. Otherwise, output magnitude maps to a 50–80 ms motor pulse. Positive error commands down motion at PWM 45; negative error commands up motion at PWM 160.

## Build and upload

Open `solar_tracker.ino` in the Arduino IDE, select the board and serial port matching the physical Arduino Uno, then compile and upload. The source uses Arduino core functions and has no additional library include. Verify the driver wiring, common ground, motor supply, and safe mechanical travel before powering the motor.

## Difference from report text

The supplied report and earlier extracted notes give 220 as the upward PWM value in one detailed controller description. The actual supplied firmware prints and applies 160. This source value is used to describe the implementation. The report also has conflicting error conventions; the source uses `topValue - bottomValue` and routes positive error to `moveDown`.
