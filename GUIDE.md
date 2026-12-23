# Guide

How to run the motor on your own computer, and where to go for the rest. Tested on Windows 11 with Python 3.12.

## 1. Get ready

You need [Git](https://git-scm.com) and [Python 3.12](https://www.python.org/downloads/). In PowerShell:

```powershell
git clone https://github.com/KD-27/DIY-motor
cd DIY-motor
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

## 2. Watch the motor lift a weight

```powershell
.venv\Scripts\python sim\watch.py
```

A window opens and the motor swings a 200 g weight from one angle to the next. Drag with the mouse to look around. The first start takes about 15 seconds, because it compiles the control code and calibrates the encoder.

## 3. Measure how well it works

```powershell
.venv\Scripts\python sim\closed_loop.py
```

This takes about a minute. It writes [results/closed_loop.png](sim/results/closed_loop.png); the [simulation page](sim/README.md#closed-loop) explains the numbers.

## 4. Test the control code

```powershell
.venv\Scripts\python firmware\tests\run.py
```

It leaves out the six chip tests until the firmware has been compiled. GitHub runs all of them on every change. To compile it yourself, see [Build and test](firmware/README.md#build-and-test).

## 5. Try your own moves

Save this as `sim\try.py` and run it the same way:

```python
import math
from motor_sim import ready

m = ready(load_inertia=1e-4)      # a small steel disc on the shaft
m.speed(100)                      # rad/s
m.run(0.3)                        # seconds
print("speed", m.omega)

m.load = -0.2                     # push against it with 0.2 Nm
m.run(0.3)
print("speed under load", m.omega, "current", m.s.iq)

m.position(m.s.position + math.pi)    # half a turn further
m.run(0.5)
print("off target by", math.degrees(m.s.position - m.s.position_ref), "degrees")
```

## The rest of the project

| To change | Open | Needs |
|---|---|---|
| The magnets, core or winding | [sim/README.md](sim/README.md) | FEMM 4.2 |
| The motor's shape | [cad/README.md](cad/README.md) | FreeCAD |
| The driver board | [pcb/driver/README.md](pcb/driver/README.md) | KiCad 10 |
| The control code | [firmware/README.md](firmware/README.md) | A C compiler (`ziglang` is enough) |

After changing the board in a motor, calibrate it as described in [firmware/README.md](firmware/README.md#calibrate-after-changing-the-board).
