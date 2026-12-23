# Driver board

![Both sides of the board](board.png)

*Left: the side facing the motor, with the encoder in the centre. Right: the side facing the cover.*

![Schematic](schematic.png)

## Swapping the board

If the board burns out, it comes off without soldering:

1. Disconnect the power, then take off the cover (four screws).
2. Unplug the CAN cable. Undo the five wire screws and the four board screws.
3. Lift the board out and unplug the temperature sensor behind it.
4. Fit the new board in reverse order, and load the firmware through the pads marked DIO and CLK.
5. Set the encoder's zero again before running the motor. It depends on how the new board sits.

The three motor wires stay on insulated posts in the motor. The two supply wires sit under their screw heads: + and - are marked on the board. If two motor wires are swapped, the motor turns the wrong way, so set the encoder's zero again after any change.

## Main parts

| Job | Part | Its limits | What we need |
|---|---|---|---|
| Transistor driver, current amplifiers, 3.3 V supply | [DRV8323RS](https://www.ti.com/lit/ds/symlink/drv8323.pdf) | 6 to 60 V; the 3.3 V supply gives 600 mA | 24 V, about 140 mA* |
| Six power transistors | [CSD18543Q3A](https://www.ti.com/lit/ds/symlink/csd18543q3a.pdf) | 60 V, 9.9 mΩ at most when cool | 24 V, 8 A peak |
| Encoder | [AS5047P](https://www.infineon.com/row/public/documents/24/49/infineon-as5047p-datasheet-en.pdf) | 14-bit, 28,000 rpm, magnet field 35 to 70 mT | 2900 rpm, 61 mT |
| Processor | [STM32G431CBU6](https://www.st.com/en/microcontrollers-microprocessors/stm32g431cb.html) | 3.3 V | Motor timer, two current converters, CAN |
| Current resistors | [WSLP1206, 5 mΩ](https://www.digikey.ca/en/products/detail/vishay-dale/WSLP12065L000FEA/1883278) | 1 W each | 0.16 W each at 8 A |
| Storage capacitors | 3 × [EEHZC1V470P](https://uk.rs-online.com/web/p/polymer-capacitors/1035178) and 9 × 10 µF ceramic | 35 V, 0.9 A each | 0.79 A each at 8 A |
| Surge protection | [SMBJ28A](https://diodes.com/part/view/SMBJ28A) | Starts at 31 V, holds below 45.4 V | Keep the board under 60 V |
| CAN bus | [TCAN332](https://www.ti.com/product/TCAN332) | 3 to 3.6 V, 1 Mbit/s | 3.3 V |
| Crystal | [ABM8-272-T3](https://abracon.com/datasheets/ABM8-272-T3.pdf) | 12 MHz, 10 pF, 50 Ω | Easy enough for the processor to start |

Figures marked * are estimates.

## Why separate transistors

A [single-chip driver (DRV8316)](https://www.ti.com/product/drv8316) would be smaller, but its transistors resist more: 95 mΩ for each pair. At 8 A it would lose 4.6 W in resistance alone. Our transistors lose about 2.4 W in total, including switching, so the board stays cooler on the back of a warm motor.

## Calculated results

From [sizing.py](sizing.py), at 2000 rpm with 40 kHz switching. All results are in [sizing.json](sizing.json).

| | 5 A | 8 A |
|---|---|---|
| Current from the 24 V supply | 3.0 A | 5.0 A |
| Heat in the six transistors | 1.2 W | 2.4 W |
| Heat in the current resistors | 0.1 W | 0.2 W |

- **Current sensing:** measures up to 14 A in both directions, in 8 mA steps.
- **Encoder magnet:** 61 mT at the planned 1 mm gap, or 55 mT with the magnet at 100 °C. It stays in range from a 0.7 to a 1.5 mm gap.
- **Crystal:** a common 16 MHz, 18 pF part was rejected because it sits right at the processor's starting limit. The chosen one needs about a sixth of that limit.

## Layout

| | |
|---|---|
| Size | 53 mm round, 1.6 mm thick |
| Copper | 6 layers: signals, ground, signals with 3.3 V, 24 V supply, ground, power |
| Narrowest track and gap | 0.15 mm and 0.13 mm |
| Holes between layers | 0.25 mm at the smallest |
| Heat in the power copper | 0.09 W at 8 A, next to 2.4 W in the transistors |

The transistors, driver chip and CAN plug face the cover. The encoder, processor, storage capacitors and temperature sensor plug face the motor.

## Checks

- KiCad's layout check passes with no errors or warnings, and the board matches the schematic.
- In the FreeCAD model of the motor, nothing overlaps. The encoder is on the shaft axis, 1.1 mm from its magnet.
- With the screws out, the board slides out of the motor without touching anything. Results: [board_fit.json](../../cad/board_fit.json).
- Every path in the power copper is 2.1 mΩ or less. Results: [copper_check.json](copper_check.json).
- KiCad's electrical check passes with no errors or warnings.
- Every pin of the driver and encoder matches its datasheet table.
- KiCad's connection list matches the parts list, and every footprint has the right pads.

## For the firmware

- Braking returns power to the supply, so limit it to keep the voltage under 28 V.
- The driver's fault signal goes to the motor timer's emergency stop input, so the timer can switch off without software.
- The encoder connects twice: SPI for the full 14-bit angle, and pulses for fast speed tracking.

## Limits

- The current sense lines run as single tracks, not as close pairs, so they may pick up switching noise. The design review will look at this.
- KiCad's printing checks (text over pads or the board's edge) are switched off.
- Wires and mating plugs are not drawn. The tightest gaps are 0.3 mm, between the CAN plug and a supply terminal, and 0.4 mm, between a motor terminal and a storage capacitor. The terminals need insulating sleeves.
- Nothing protects the board if the supply is connected backwards.
- Transistor heat assumes 1.6 times the cool resistance and 40 ns switching edges. Heat on the finished board is checked after layout.
- The encoder field assumes an N35 magnet and ignores stray field from the motor's own magnets.
- The crystal limit of 1.5 mA/V comes from ST's forum answers about other STM32 chips, not from this chip's datasheet.
