# Film

The last output of this project is a film of 103 seconds, in the style of [DIY Drone](https://github.com/KD-27/diy-drone)'s. We recorded pictures and clips at every stage, so it shows how the motor went from a specification to a working simulation.

**Style:** 1920 × 1080, 30 frames per second. Cream background `#f4f0ea`, copper accent `#b06834`, Segoe UI. Short labels, no jargon.

| # | Scene | Recorded during | Status |
|---|---|---|---|
| 1 | Title: the motor turning slowly | Motor in FreeCAD | Recorded: `film_motor.py` |
| 2 | How we started: the specification, one figure at a time | Motor in FreeCAD | Recorded: `film_motor.py` |
| 3 | The magnetic field as the rotor turns | Magnetic design | Recorded: `film_magnetics.py` |
| 4 | The design review: heat on the board, before and after | Driver and encoder board | Recorded: `film_loop.py` |
| 5 | Exploded view with every part named | Motor in FreeCAD | Recorded: `film_motor.py` |
| 6 | Putting it together | Motor in FreeCAD | Recorded: `film_motor.py` |
| 7 | Cut open: air gap, coils, bearings, encoder magnet | Motor in FreeCAD | Recorded: `film_motor.py` |
| 8 | Schematic, copper layers, and the board turning | Driver and encoder board | Recorded: `film_board.py` |
| 8b | Easy to repair: swapping a burnt board | Driver and encoder board | Recorded: `film_motor.py` |
| 9 | Closed loop: holding speed under load, and lifting a weight | Closed loop in simulation | Recorded: `film_loop.py` |
| 10 | Results, and the end card saying it is simulated, not built | Version 1 release | Recorded: `film_loop.py` |

`film.py` joins the clips into `diy-motor-v1.0-video.mp4`. The film is attached to the [v1.0 release](https://github.com/KD-27/DIY-motor/releases/tag/v1.0). The clips stay in `media/footage/` on this computer, and the scripts here remake them.

![The magnetic field, simulated in FEMM](magnetics.png)
