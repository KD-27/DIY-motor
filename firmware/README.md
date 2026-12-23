# Firmware

The program that runs the motor. It controls torque, speed or position 20,000 times a second.

| Folder | What it holds |
|---|---|
| `control/` | The control code. It touches no hardware, so the same file runs on the board and in the simulation. |
| `board/` | Start-up, pins, sensors and CAN bus for the board's STM32G431 processor |
| `tests/` | 30 tests, run on a computer and by GitHub on every change |

## How it works

1. **Read:** three phase currents, the supply voltage and the encoder angle.
2. **Plan:** the position loop asks for a speed, the speed loop asks for a torque, and the current loop makes that torque.
3. **Switch:** the six transistors turn the result into voltages at 40 kHz.

**Braking:** a power supply cannot take energy back. The motor therefore turns braking energy into heat in its own windings, and never brakes harder than they can absorb.

## Calibrate after changing the board

A new board does not know how its encoder sits against the magnets. Its red light blinks until it is calibrated:

1. Make sure the shaft can turn freely.
2. Send the calibrate command. The shaft slowly turns forwards, backwards and forwards again, which takes about 6 seconds.
3. The green light blinks. The board stores the result and keeps it without power.

Crossed motor wires are found and corrected in the same step, so their order does not matter.

## CAN bus commands

1 Mbit/s, 8 bytes, sent to `0x100`. Byte 0 says what to do and bytes 4 to 7 hold a value (32-bit float).

| Byte 0 | Action | Value |
|---|---|---|
| 0 | Off, and clear a fault | none |
| 1 | Torque | Nm |
| 2 | Speed | rad/s |
| 3 | Position | rad |
| 4 | Calibrate | none |
| 10 | Set the inertia of rotor and load together. Only while off, and lost when power goes. | kg·m² |

Repeat the command at least 4 times a second. If commands stop, the motor lets go. The motor reports its state 100 times a second on `0x101`; `control/commands.h` lists the bytes.

## When it stops itself

| Number | Reason |
|---|---|
| 1 | Over 12 A, or a current sensor failed |
| 2 | Supply below 10 V or above 30 V |
| 3 | Encoder missing or jumping |
| 4 | Winding above 130 °C or board above 135 °C. Before that, the current is lowered: from 110 °C in the winding or 115 °C on the board. |
| 5 | Driver chip reports a fault, for example a short circuit |
| 6 | Calibration failed: shaft held, or a loose encoder magnet |
| 7 | Not calibrated yet |

## Build and test

```sh
sh firmware/build.sh
python firmware/tests/run.py
```

The first line needs `arm-none-eabi-gcc`. Without it, `ziglang` from pip works too; `build.sh` shows how. The tests need `numpy`, `mujoco`, `unicorn` and `pyelftools`.

## Limits

- The compiled program was run in a processor emulator with simple stand-ins for the chip's hardware. It has not run on a real chip.
- The winding temperature plug must be connected, or the motor reports fault 4.
