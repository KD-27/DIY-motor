# DIY Motor

A closed-loop brushless motor designed from scratch: the motor, its built-in encoder, its driver board and its control software.

> [!WARNING]
> **Simulation project.** Nothing has been built, and the design is still in progress.

![The motor cut open, showing its coils, bearings, encoder magnet and driver board](media/cutaway.png)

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
