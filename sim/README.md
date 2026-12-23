# Simulation

## Magnetic design

`motor_fem.py` draws the motor in FEMM and measures its torque, flux and steel saturation. It is a 2D simulation with the magnets at about 80 °C.

![Flux linkage, cogging torque and torque against current](results/magnetics.png)

| Result | Value |
|---|---|
| Torque at 5 A | 0.33 Nm |
| Torque at 8 A | 0.52 Nm |
| Torque ripple at 5 A | 1.3% peak to peak |
| Cogging torque | About 2 mNm peak to peak |
| Top speed with no load, 24 V | About 3030 rpm |
| Winding resistance at 80 °C | 0.108 Ω per phase, estimated |
| Heat in the copper at 8 A | 10.3 W, estimated |
| Tooth flux density | 1.50 T |
| Rotor ring flux density | 1.91 T, close to saturation |

Currents are peak values per phase. All numbers are in [magnetics.json](results/magnetics.json).

**Check:** torque worked out separately from the magnet flux agrees with FEMM's own torque to within 0.1% at 5 A.

### Design

| Part | Size |
|---|---|
| Rotor | 60 mm outside, 2.5 mm steel ring |
| Magnets | 14 × N42SH, 2.5 mm thick, covering 85% of the ring |
| Air gap | 0.7 mm |
| Core | 48.6 mm across, 15 mm long, 12 teeth, each 5 mm wide |
| Winding | 15 turns per tooth, star connected, copper filling 40% of the slot |

### Limits

- Steel losses and temperatures are not checked yet, so 8 A is not proven as a continuous current ([issue 3](https://github.com/KD-27/DIY-motor/issues/3)).
- 2D simulation leaves out flux lost at the ends of the motor, so the real torque would be a little lower.
- Cogging is small enough that mesh error of about 0.4 mNm matters.

### Run it

Needs Windows, [FEMM 4.2](https://www.femm.info) and Python with `numpy`, `matplotlib` and `pyfemm`. It takes about a minute.

```powershell
python sim/motor_fem.py
```
