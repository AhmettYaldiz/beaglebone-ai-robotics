# Hardware notes

This wiring was used for the BeagleBone AI course prototype. The GPIO numbers are specific to the board and kernel configuration; the source resolves the motor, sonar and encoder lines using the GPIO controller and line number.

| Component | Signal | Pin | Controller / board sysfs GPIO |
|---|---|---|---|
| Right motor | ENA | P9.14 | eHRPWM3A, channel 0 |
| Left motor | ENB | P9.16 | eHRPWM3B, channel 1 |
| Right motor | IN1 (reverse) | P8.07 | GPIO6_5 / 165 |
| Right motor | IN2 (forward) | P8.08 | GPIO6_6 / 166 |
| Left motor | IN3 (forward) | P8.09 | GPIO6_18 / 178 |
| Left motor | IN4 (reverse) | P8.10 | GPIO6_4 / 164 |
| HC-SR04 | TRIG | P8.36a | GPIO8_10 / 234 |
| HC-SR04 | ECHO | P9.17a | GPIO7_17 / 209 |
| Right encoder | Pulses | P9.25 | GPIO6_17 / 177 |
| Left encoder | Pulses | P9.18a | GPIO7_16 / 208 |
| Red LED | Output | P8.11 | GPIO3_11 / 75 |
| Yellow LED | Output | P8.12 | GPIO3_10 / 74 |
| Green LED | Output | P8.15 | GPIO4_3 / 99 |
| Button | Input | P8.20 | GPIO6_30 / 190 |

The original board used a customized RoboticsCape device tree for the panel. The full board-specific DTB and DTS are not redistributed here. A compatible device-tree configuration is required for hardware access; the software tests do not require it.

Before any hardware run, disconnect motor power during setup, confirm a common ground and use suitable level conversion for the HC-SR04 ECHO signal. Check the pin multiplexing and motor driver connections for the actual board. Do not replace boot configuration with files from an unverified board.

The original panel controller uses a 25 cm obstacle threshold and a 30 cm recovery threshold. It requests STOP after three consecutive sensor read errors; it may retain its previous motor command during the first two errors. This is a prototype limitation, not a safety-rated stop system.
