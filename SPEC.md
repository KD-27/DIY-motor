# DIY Motor: Specification v1.0

**Status:** approved 23 December 2026. Simulation project: nothing will be built.

## Goal

A closed-loop brushless motor designed from scratch: the motor, its built-in encoder, its driver board and its control software. Everything is tested in simulation, for learning and as a demo.

## Motor

Figures marked * are estimates.

| Item | Specification |
|---|---|
| Type | Brushless outrunner, 12 slots and 14 magnets |
| Size | 60 mm across, 58 mm long, plus 12 mm of shaft |
| Weight | About 440 g without electronic parts* |
| Torque | 0.33 Nm continuous standing alone, 0.52 Nm when mounted on metal (target 0.3 to 0.5 Nm) |
| Supply | 24 V |
| Top speed | About 2900 rpm with no load* |
| Core | Our own laminated steel design |
| Manufacturing | Not limited by cost or tools, because it is simulated only |

## Encoder and driver

One round board on the back of the motor.

| Item | Specification |
|---|---|
| Encoder | 14-bit magnetic sensor facing a magnet on the shaft end (AS5047P) |
| Processor | STM32G431 |
| Power stage | Three-phase driver with current sensing, 24 V, 8 A peak* |
| Control | Closed-loop torque, speed and position (field-oriented control) |
| Repair | The board can be swapped with a screwdriver, without soldering |

## Software

| Layer | Choice |
|---|---|
| Magnetic simulation | FEMM |
| Motor design | FreeCAD |
| Circuit board | KiCad |
| Motion and control simulation | MuJoCo |

## Milestones

| # | Milestone | Done when |
|---|---|---|
| 0 | Specs agreed | Done |
| 1 | Magnetic design | Simulated torque reaches 0.3 to 0.5 Nm, with losses and heat checked |
| 2 | Motor in FreeCAD | All parts modelled and fit together, weight and inertia exported for the simulation |
| 3 | Driver and encoder board | Passes KiCad's electrical and layout checks, plus a design review and heat calculations |
| 4 | Control firmware | Compiles for the board, and its control code passes tests on a computer |
| 5 | Closed loop in simulation | Holds torque, speed and position targets in MuJoCo, with encoder and current sensor errors included |
| 6 | Version 1 release | Guide, and a film like DIY Drone's ([plan](media/README.md)) |

## Not in version 1

Building the real motor, and a gearbox.
