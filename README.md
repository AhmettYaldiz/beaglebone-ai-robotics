# BeagleBone AI Mobile Robot

A two-wheel mobile robot developed in C for my Embedded and Real-Time Systems course at the University of Murcia during my Erasmus+ exchange.

The robot uses an ultrasonic sensor to detect obstacles and a simple state machine to decide when to move forward, turn or stop. The motor and sensor interfaces are separated into a small C library.

## Hardware

- BeagleBone AI (AM5729, Debian 10, Linux 4.14)
- L298N motor driver and two DC motors
- HC-SR04 ultrasonic distance sensor
- Two wheel encoders
- Three status LEDs and a control button

The project uses Linux GPIO and PWM through sysfs.

## Code structure

| Path | Purpose |
| --- | --- |
| `include/robot.h` | Public library interface |
| `src/hardware.c` | GPIO mapping and PWM access |
| `src/motors.c` | Motor direction, duty cycle and stop logic |
| `src/sonar.c` | Ultrasonic distance measurement |
| `src/encoders.c` | Encoder pulse counting |
| `src/robot.c` | Initialization and cleanup |
| `src/main.c` | CLI and obstacle avoidance controller |
| `examples/` | Small examples using the library |
| `tests/` | Automated software checks |

## Build and test

On Linux with GCC and Make:

```sh
make
make test
./robot_demo --test-all
```

The build produces the static library `librobot.a` and the `robot_demo` executable. The automated tests do not require the robot.

```sh
./robot_demo --help
./robot_demo --simulate
./robot_demo --panel-demo
```

The software tests cover encoder counting, GPIO mapping, CLI validation and the motor test interlock. The 36 decision, state transition and hysteresis checks also pass.

## Control logic

The robot starts in STOP mode. The button enables autonomous movement or stops it. A reading of 25 cm or less triggers an obstacle response; a reading of at least 30 cm is required to resume forward movement after turning. The LEDs indicate the current state.

The controller uses different PWM duty cycles for the two motors to compensate for mechanical differences. Encoders can be read independently but are not used for closed-loop speed control in this version.

See [hardware notes](docs/hardware.md) for the board-specific configuration.

## Limitations

This is an academic prototype, not a production robot. Timing is approximate on general-purpose Linux. The front-facing sensor has a limited field of view and the controller is not a full navigation system. The repository contains the obstacle-avoidance version; it does not claim to implement the later distance and turning exercises. The portfolio build was tested on a Linux host without the physical robot attached.

The original course submission and board-specific device-tree image are not included.
