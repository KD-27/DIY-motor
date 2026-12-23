# Driver and encoder board

One round board on the back of the motor. It measures the shaft angle, runs the control software and drives the three phases.

**Status:** schematic and layout done. The design review and heat check are next.

| Folder | What it holds |
|---|---|
| [driver](driver/README.md) | The board: parts, schematic and calculations |
| tools | Scripts that write the schematic, route the copper and run KiCad's checks |

To rebuild and check it, run these from the project folder in Git Bash:

    python pcb/driver/sizing.py
    python pcb/driver/design.py
    bash pcb/tools/erc.sh driver
    "C:/Program Files/KiCad/10.0/bin/python.exe" pcb/tools/layout.py driver drc

`design.py` writes the KiCad schematic, so change that file instead of editing the schematic by hand.

To lay the board out again from nothing (the routing takes 5 to 15 minutes), with `KPY` standing for KiCad's own Python, as in the last line above:

    KPY pcb/tools/layout.py driver place
    python pcb/tools/router.py driver
    KPY pcb/tools/layout.py driver finish step
    python pcb/driver/copper.py
    freecadcmd cad/board_fit.py

- **Placement:** [placement.py](driver/placement.py) holds the position of every part, the copper areas and the track widths.
- **Router:** [router.py](tools/router.py) needs numpy, scipy, opencv and numba. If it ends with "NOT FINISHED", set `WARM=1` and run it again to continue. `NOW` and `MEMORY` change how strongly nets push each other away.
- **Leftovers:** [patch.py](tools/patch.py) joins single connections. The finished board needed it once, for the phase C sense line.
