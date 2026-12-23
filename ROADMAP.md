# Roadmap and progress

We work through the milestones in order, without fixed deadlines. This page records when each one really started and finished.

- **What each milestone needs:** [SPEC.md](SPEC.md#milestones)
- **Tasks:** [open issues](https://github.com/KD-27/DIY-motor/issues), grouped by [milestone](https://github.com/KD-27/DIY-motor/milestones)

| # | Milestone | Status | Started | Finished |
|---|---|---|---|---|
| 0 | Specs agreed | Done | 2026-12-23 | 2026-12-23 |
| 1 | Magnetic design | Done | 2026-12-23 | 2026-12-23 |
| 2 | Motor in FreeCAD | Done | 2026-12-23 | 2026-12-23 |
| 3 | Driver and encoder board | Done | 2026-12-23 | 2026-12-23 |
| 4 | Control firmware | Done | 2026-12-23 | 2026-12-23 |
| 5 | Closed loop in simulation | Done | 2026-12-23 | 2026-12-23 |
| 6 | Version 1 release | Done | 2026-12-23 | 2026-12-23 |

## How we work

1. Pick the next open issue in the current milestone.
2. Do the work on its own branch and open a pull request that closes the issue.
3. Check it against the issue's "Done when" line before merging.
4. Record pictures or a clip of each stage for the [film](media/README.md).
5. When a milestone's issues are all closed, fill in its dates here and add a line to the log.

## Log

- **2026-12-23:** Project started. Motor type, size, voltage and purpose agreed. Designed the core, magnets and winding: 0.33 Nm at 5 A and 0.52 Nm at 8 A in simulation. Specification approved. Milestone 0 finished. Checked losses and heat: 0.33 Nm continuous without a heatsink, 0.52 Nm on a metal mount. Milestone 1 finished. Planned the film and recorded its first clip. Milestone 2 started: modelled every part in FreeCAD and checked that they fit, and recorded five more film scenes. Checked the strength of the turning parts and exported the motor to MuJoCo. Milestone 2 finished. Milestone 3 started: chose the driver board's parts and drew its schematic, which passes KiCad's electrical check. Laid out the board: it passes KiCad's layout check, fits the motor, and can be swapped without soldering. Reviewed the board: fixed uneven current readings, added thermal pads, changed five parts to 125 °C versions, and exported the manufacturing files. Milestone 3 finished. Wrote the control firmware: it passes 30 tests, also as the compiled chip program in a processor emulator, and GitHub compiles it on every change. Milestone 4 finished. Ran the control code on the simulated motor with sensor errors included: it holds torque, speed and position, and agrees with the magnetic design. Milestone 5 finished. Wrote the guide and followed it in a fresh copy, finished the film, and released v1.0. Milestone 6 finished.
