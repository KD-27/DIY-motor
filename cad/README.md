# Motor design

The whole motor, drawn in FreeCAD by a script. Its core, magnet and winding sizes come straight from the [magnetic simulation](../sim/README.md), so the two always agree.

![Every part of the motor, spread out along the shaft](../media/exploded.png)

| | |
|---|---|
| Diameter | 60 mm |
| Length | 58 mm, plus 12 mm of shaft |
| Weight | 441 g, calculated, without electronic parts |
| Shaft | 6 mm, stainless steel |
| Bearings | 2 × MR126ZZ (6 × 12 × 4 mm) |

![The motor cut open](../media/cutaway.png)

## How it fits together

1. The core is pressed onto the tube of the base, with coils wound on its insulated teeth.
2. A bearing sits at each end of the tube. A spring washer behind the back one takes up any play.
3. The shaft, bell, steel ring and magnets slide in from the front as one piece. A clip at the back holds them.
4. The encoder magnet sits in a brass holder on the back end of the shaft. Brass keeps the steel shaft from disturbing its field.
5. The driver board screws to the back of the base, with the encoder chip 1 mm from the magnet. The cover closes it and has four M3 threads for mounting.
6. The motor wires end in ring terminals on insulated posts, with brass threads inside. The board screws down onto them, so it [comes off without soldering](../pcb/driver/README.md#swapping-the-board).
7. Raised lands inside the cover press soft thermal pads onto the board's hot chips.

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

## Strength

`strength.py` tests the shaft, bell and ring in CalculiX. All results are in [strength.json](strength.json).

| Load | Most stressed part | Safety factor | Magnets move |
|---|---|---|---|
| 30 N sideways on the shaft, 5 mm from its end | Shaft, 33 MPa | 6.2 | 4.4 µm |
| 1.57 Nm, three times the 8 A torque | Shaft, 45 MPa | 4.6 | 0.7 µm |
| 20 N sideways pull on the ring | Bell, 6.7 MPa | 36 | 5.8 µm |
| 4350 rpm, 1.5 times top speed | Ring, 2.3 MPa | 160 | 0.3 µm |

- **Air gap:** it is 700 µm, so these movements are about 1% of it. If the rotor sat 0.05 mm off-centre, the magnets would pull it sideways with about 5 N. The rotor is about 30 times stiffer than that pull, so it cannot snap over to the core.
- **Vibration:** the lowest natural frequency is about 660 Hz. Top speed is 48 turns a second, well below it.
- **Bearings:** with 30 N on the shaft, the front bearing carries 60 N. That is about a fifth of its rating, for roughly 14,000 hours at 2000 rpm.
- **Checks:** shaft stress agrees with a hand calculation (33 and 31 MPa). A coarser mesh gives the same movements within 0.3 µm, though it misses the stress peak at the bearing.

## Limits

- The strength check treats glued and pressed joints as solid, and the bearings as rigid with no play.
- The gaps are at exact sizes. Manufacturing tolerances are not included.
- This model has a plain disc for the board. `board_fit.py` checks the real one. Coil ends and phase wires are not drawn.
- The wire posts have not been tested for strength.
- The coils nearly touch (0.23 mm), which needs careful winding or a strip of insulation between them.

## Files

| File | Contents |
|---|---|
| `motor.FCStd` | The model, for FreeCAD |
| `export/motor.step` | The model, for any other CAD program |
| `motor.py` | Builds the model, checks the fit and exports it: `freecadcmd cad/motor.py` |
| `board_fit.py` | Puts the real circuit board in the motor, and checks that it fits and comes out |
| `strength.py` | Checks strength, movement, vibration and bearing life |
| `colours.py` | Colours the model inside the FreeCAD app |

Hardware licence: [CERN-OHL-P-2.0](LICENSE).
