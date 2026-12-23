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

- 2D simulation leaves out flux lost at the ends of the motor, so the real torque would be a little lower.
- Cogging is small enough that mesh error of about 0.4 mNm matters.

### Run it

Needs Windows, [FEMM 4.2](https://www.femm.info) and Python with `numpy`, `matplotlib` and `pyfemm`. It takes about a minute.

```powershell
python sim/motor_fem.py
```

## Losses and heat

`motor_losses.py` turns the changing magnetic field into heat, then works out temperatures with a simple heat network. The driver board's heat is included, because it leaves through the same base.

![Heat sources, and continuous torque against speed](results/losses.png)

**The motor meets its target:** it can run at 5 A (0.33 Nm) continuously with no heatsink. For 8 A (0.52 Nm) it must be mounted on metal.

| At 2000 rpm, 25 °C room | 5 A | 8 A |
|---|---|---|
| Torque | 0.33 Nm | 0.52 Nm |
| Power at the shaft | 64 W | 104 W |
| Total heat, with the driver board | 10.4 W | 19.2 W |
| Efficiency, motor only | 89% | 87% |
| Winding, standing alone | 106 °C | 214 °C, too hot |
| Winding, on a 100 × 100 mm aluminium plate | 65 °C | 110 °C |

Limits used: 120 °C for the winding and 80 °C for the magnets. Top speed on 24 V is about 2880 rpm with no load, 2750 rpm at 5 A and 2660 rpm at 8 A, keeping 5% of the voltage in reserve.

**Check with worse cooling:** with half the assumed cooling, 5 A would take the winding to 132 °C, over its limit. It could then run at 4.5 A (0.29 Nm). The firmware lowers the current when the winding gets hot.

**For the driver board:** the DRV8316 driver chip considered at first would give off about 1.8 W at 5 A and 4.6 W at 8 A in its transistors alone, using its 95 mΩ rating. That is a lot for one small chip at 8 A, so the board uses separate transistors.

### Limits

- Cooling and contact figures are typical values, not measurements.
- Core steel is NO20-13, using the maker's maximum loss of 13 W/kg at 1.0 T and 400 Hz, plus 50% for cutting and stacking.
- Magnet and rotor ring losses assume currents flow freely, which should overstate them.
- Bearing friction, air drag and extra copper loss at high frequency are left out.

Sources: [thyssenkrupp powercore 020-130Y320](https://www.thyssenkrupp-steel.com/media/content_1/publikationen/produktinformationen/powercore_no/thyssenkrupp_powercore_020-130y320_product_information_steel_en.pdf), [TI DRV8316](https://www.ti.com/product/DRV8316).

## Motion model

[`model/motor.xml`](model/motor.xml) is the motor for MuJoCo, with weights and inertia from the exact CAD shapes. `cad/motor.py` writes it, so it needs no editing by hand.

| | |
|---|---|
| Still parts | 287 g |
| Turning parts | 154 g |
| Rotor inertia about the shaft | 1.04 × 10⁻⁴ kg·m² |

**Check:** the model weighs the same as the CAD, and speeds up under 0.33 Nm exactly as the inertia predicts. Friction, the driver and the control loop are added in the closed-loop simulation below.

## Closed loop

`motor_sim.py` joins everything: MuJoCo moves the shaft and its load, and the board's own [control code](../firmware/README.md) runs the motor. The code sees only what the real processor would, which is raw sensor counts. `closed_loop.py` then measures how well it works.

![Torque, speed and position steps, load changes, and position error of 8 motors](results/closed_loop.png)

| Test | Result |
|---|---|
| Torque step to 0.33 Nm | 90% reached in 0.3 ms |
| Speed step to 1910 rpm | 65 ms, 0.5% overshoot |
| Quarter turn | 121 ms to within 1°, 0.2° overshoot |
| Sudden 0.3 Nm load at 1910 rpm | Slows by 90 rpm, back in 13 ms |
| Sudden 0.3 Nm load while holding position | Pushed 4.6°, back in 46 ms |
| Lifting 200 g on a 100 mm arm by half a turn | 130 ms, no overshoot |

**Sensor errors.** Eight simulated motors each got their own random errors. All of them calibrated themselves and ran:

| Error | Worst of 8 motors |
|---|---|
| Torque | 2.7% low |
| Speed | 0.8 rpm off on average, 8.8 rpm ripple, at 955 rpm |
| Position | 0.32° |

Motors with four times these errors still ran: torque was up to 9% off and position 0.5°. Losing 5% of the encoder's messages made no clear difference.

### Agreement with the magnetic design

| | Magnetic design | Closed loop |
|---|---|---|
| Torque at 5 A | 0.327 Nm | 0.326 Nm |
| Torque at 8 A | 0.522 Nm | 0.524 Nm |
| Top speed, no load | 2880 rpm | 2840 rpm |
| Top speed at 5 A | 2750 rpm | 2660 rpm |
| Top speed at 8 A | 2660 rpm | 2560 rpm |

The closed loop is up to 4% slower because it includes friction and losses in the driver, which the magnetic design leaves out. Without them it agrees within 2%.

### What is included

| Part | Modelled as |
|---|---|
| Encoder | 14 bits, 0.068° noise, answer one step (50 µs) old, magnet off centre by up to 0.75° |
| Current sensors | 12 bits, noise, offset, and gain errors from the board's real copper plus the parts' tolerance |
| Driver | Transistor and shunt resistance, 100 ns switching pause, delay of the processor |
| Supply | 24 V that cannot take energy back, so braking pushes its voltage up |
| Motor | Winding resistance and inductance, cogging, ripple, and drag from core losses |

### Limits

- Voltages are averaged over each switching period, so current ripple from switching is not simulated.
- The control code must know the inertia of the load. Told half the real value, the arm overshot by 11°. Told double, it did not overshoot.
- Steel saturation above 8 A, temperature changes while running, and flexing parts are left out.

### Run it

```powershell
python sim/closed_loop.py
```

It takes about a minute and needs `numpy`, `mujoco`, `matplotlib` and `ziglang` (or `gcc`) to compile the control code.
