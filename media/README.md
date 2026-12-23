# Film

The last output of this project is a film of about 85 seconds, in the style of [DIY Drone](https://github.com/KD-27/diy-drone)'s. We record pictures and clips at every stage, so it can show how the motor went from a specification to a working simulation.

**Style:** 1920 × 1080, 30 frames per second. Cream background `#f4f0ea`, copper accent `#b06834`, Segoe UI. Short labels, no jargon.

| # | Scene | Recorded during | Status |
|---|---|---|---|
| 1 | Title: the motor turning slowly | Motor in FreeCAD | Recorded: `film_motor.py` |
| 2 | How we started: the specification, one figure at a time | Motor in FreeCAD | Recorded: `film_motor.py` |
| 3 | The magnetic field as the rotor turns | Magnetic design | Recorded: `film_magnetics.py` |
| 4 | Where the heat comes from | Magnetic design | Picture: [losses.png](../sim/results/losses.png) |
| 5 | Exploded view with every part named | Motor in FreeCAD | Recorded: `film_motor.py` |
| 6 | Putting it together | Motor in FreeCAD | Recorded: `film_motor.py` |
| 7 | Cut open: air gap, coils, bearings, encoder magnet | Motor in FreeCAD | Recorded: `film_motor.py` |
| 8 | Schematic, copper layers, and the board turning | Driver and encoder board | Recorded: `film_board.py` |
| 8b | Easy to repair: swapping a burnt board | Driver and encoder board | Recorded: `film_motor.py` |
| 9 | Closed loop: torque, speed and position tests | Closed loop in simulation | To record |
| 10 | Results, and the end card saying it is simulated, not built | Version 1 release | To record |

Clips go in `media/footage/`, which stays on this computer. The scripts here remake them.

![The magnetic field, simulated in FEMM](magnetics.png)
