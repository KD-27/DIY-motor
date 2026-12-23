# Motor design

The whole motor, drawn in FreeCAD by a script. Its core, magnet and winding sizes come straight from the [magnetic simulation](../sim/README.md), so the two always agree.

![Every part of the motor, spread out along the shaft](../media/exploded.png)

| | |
|---|---|
| Diameter | 60 mm |
| Length | 58 mm, plus 12 mm of shaft |
| Weight | 435 g, calculated, without electronic parts |
| Shaft | 6 mm, stainless steel |
| Bearings | 2 × MR126ZZ (6 × 12 × 4 mm) |

![The motor cut open](../media/cutaway.png)

## How it fits together

1. The core is pressed onto the tube of the base, with coils wound on its insulated teeth.
2. A bearing sits at each end of the tube. A spring washer behind the back one takes up any play.
3. The shaft, bell, steel ring and magnets slide in from the front as one piece. A clip at the back holds them.
4. The encoder magnet sits in a brass holder on the back end of the shaft. Brass keeps the steel shaft from disturbing its field.
5. The driver board screws to the back of the base, with the encoder chip 1 mm from the magnet. The cover closes it and has four M3 threads for mounting.

## Fit check

No parts overlap, except screws in their threads. All results are in [fit_check.json](fit_check.json).

| Gap | Size |
|---|---|
| Core to magnets | 0.70 mm |
| Coil to the next coil | 0.23 mm |
| Coil to the core, filled by insulation | 0.22 mm |
| Coil to the bell | 3.5 mm |
| Turning ring to the base | 1.0 mm |
| Encoder magnet to the chip | 1.0 mm |

**The winding fits:** 15 turns of 0.87 mm wire (0.95 mm with enamel) go on each tooth, in layers of 8, 5 and 2. The wire comes to 2.85 m per phase, so its resistance is about 5% lower than the simulation assumed.

## Limits

- These are gaps at exact sizes. Manufacturing tolerances are not included.
- Strength and movement under load are not checked yet ([issue 6](https://github.com/KD-27/DIY-motor/issues/6)).
- The board is a plain disc until the circuit is designed. Coil ends and phase wires are not drawn.
- The coils nearly touch (0.23 mm), which needs careful winding or a strip of insulation between them.

## Files

| File | Contents |
|---|---|
| `motor.FCStd` | The model, for FreeCAD |
| `export/motor.step` | The model, for any other CAD program |
| `motor.py` | Builds the model, checks the fit and exports it: `freecadcmd cad/motor.py` |
| `colours.py` | Colours the model inside the FreeCAD app |

Hardware licence: [CERN-OHL-P-2.0](LICENSE).
