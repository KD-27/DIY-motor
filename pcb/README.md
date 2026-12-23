# Driver and encoder board

One round board on the back of the motor. It measures the shaft angle, runs the control software and drives the three phases.

**Status:** parts chosen and schematic drawn. Layout is next.

| Folder | What it holds |
|---|---|
| [driver](driver/README.md) | The board: parts, schematic and calculations |
| tools | Scripts that write the schematic and run KiCad's checks |

To rebuild and check it, run these from the project folder in Git Bash:

    python pcb/driver/sizing.py
    python pcb/driver/design.py
    bash pcb/tools/erc.sh driver

`design.py` writes the KiCad schematic, so change that file instead of editing the schematic by hand.
