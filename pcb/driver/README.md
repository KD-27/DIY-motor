# Driver board: parts and schematic

![Schematic](schematic.png)

## Main parts

| Job | Part | Its limits | What we need |
|---|---|---|---|
| Transistor driver, current amplifiers, 3.3 V supply | [DRV8323RS](https://www.ti.com/lit/ds/symlink/drv8323.pdf) | 6 to 60 V; the 3.3 V supply gives 600 mA | 24 V, about 140 mA* |
| Six power transistors | [CSD18543Q3A](https://www.ti.com/lit/ds/symlink/csd18543q3a.pdf) | 60 V, 9.9 mΩ at most when cool | 24 V, 8 A peak |
| Encoder | [AS5047P](https://www.infineon.com/row/public/documents/24/49/infineon-as5047p-datasheet-en.pdf) | 14-bit, 28,000 rpm, magnet field 35 to 70 mT | 2900 rpm, 61 mT |
| Processor | [STM32G431CBU6](https://www.st.com/en/microcontrollers-microprocessors/stm32g431cb.html) | 3.3 V | Motor timer, two current converters, CAN |
| Current resistors | [WSLP1206, 5 mΩ](https://www.digikey.ca/en/products/detail/vishay-dale/WSLP12065L000FEA/1883278) | 1 W each | 0.16 W each at 8 A |
| Storage capacitors | 3 × [EEHZC1V470P](https://uk.rs-online.com/web/p/polymer-capacitors/1035178) and 8 × 10 µF ceramic | 35 V, 0.9 A each | 0.82 A each at 8 A |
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

## Checks

- KiCad's electrical check passes with no errors or warnings.
- Every pin of the driver and encoder matches its datasheet table.
- KiCad's connection list matches the parts list, and every footprint has the right pads.

## For the firmware

- Braking returns power to the supply, so limit it to keep the voltage under 28 V.
- The driver's fault signal goes to the motor timer's emergency stop input, so the timer can switch off without software.
- The encoder connects twice: SPI for the full 14-bit angle, and pulses for fast speed tracking.

## Limits

- Nothing protects the board if the supply is connected backwards.
- Transistor heat assumes 1.6 times the cool resistance and 40 ns switching edges. Heat on the finished board is checked after layout.
- The encoder field assumes an N35 magnet and ignores stray field from the motor's own magnets.
- The crystal limit of 1.5 mA/V comes from ST's forum answers about other STM32 chips, not from this chip's datasheet.
