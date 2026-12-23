# DIY Motor

A closed-loop brushless motor designed from scratch: the motor, its built-in encoder, its driver board and its control software.

> [!WARNING]
> **Simulation project.** Everything here is designed and tested in simulation. Nothing has been built.

![The motor cut open, showing its coils, bearings, encoder magnet and driver board](media/cutaway.png)

**What the simulation shows**

- 0.33 Nm of continuous torque with no heatsink, and 0.52 Nm when mounted on metal
- Holds torque, speed and position, with sensor errors included
- A burnt driver board swaps with a screwdriver, without soldering

- [**Run it yourself**](GUIDE.md)
- [Film (103 seconds)](https://github.com/KD-27/DIY-motor/releases/tag/v1.0)
- [Specification](SPEC.md)
- [Roadmap and progress](ROADMAP.md)

| Folder | Contents |
|---|---|
| `cad/` | FreeCAD motor design |
| `pcb/` | KiCad driver and encoder board |
| `media/` | Pictures and the film plan |
| `sim/` | Magnetic (FEMM) and motion (MuJoCo) simulation |
| `firmware/` | Motor control code |

Code is under the [MIT licence](LICENSE). Hardware is under [CERN-OHL-P-2.0](cad/LICENSE).
