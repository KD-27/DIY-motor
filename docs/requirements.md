# Requirements and decisions

Decided 2026-12-23.

| Item | Decision |
| --- | --- |
| Purpose | Learning and demo |
| Scope | Simulation only: no parts will be bought or made, so assume the best manufacturing methods |
| Motor type | Brushless outrunner, 12 slots and 14 magnets |
| Size | About 60 mm outside diameter |
| Torque target | 0.3-0.5 Nm continuous (to be confirmed by simulation) |
| Supply | 24 V |
| Encoder | Built in: 14-bit magnetic sensor on the shaft axis (candidate: AS5047P) |
| Driver | Round board on the back of the motor: STM32G4, three-phase driver, current sensing |
| Control | Closed-loop torque, speed and position (field-oriented control) |