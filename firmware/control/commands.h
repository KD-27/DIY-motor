/* What travels on the CAN bus, and the board's temperature sensors. No hardware here either. */
#ifndef COMMANDS_H
#define COMMANDS_H
#include "motor.h"

#define CAN_COMMAND 0x100           /* to the motor: byte 0 what to do, bytes 4 to 7 the value as a float */
#define CAN_STATUS 0x101            /* from the motor, 100 times a second */
#define COMMAND_INERTIA 10
#define COMMAND_TIMEOUT 5000        /* steps (0.25 s): without a new command the motor lets go */

/* byte 0: 0 off (also clears a fault), 1 torque in Nm, 2 speed in rad/s, 3 position in rad, 4 calibrate, 10 inertia of rotor and load in kg m2 (while off) */
int command_receive(motor_t *m, const uint8_t data[8], uint8_t length);    /* returns 0 if refused */
void command_watch(motor_t *m, uint32_t steps_since_last);
/* byte 0 mode and fault, 1 supply in 0.2 V, 2-3 torque in mNm, 4-5 speed in 0.02 rad/s, 6-7 angle (65536 = one turn) */
void command_status(const motor_t *m, uint8_t data[8]);

float sensor_celsius(uint16_t counts);      /* 10k NTC (B 3380) with 10k to 3.3 V. Unplugged or shorted reads 200, so the motor stops. */
int encoder_frame(uint16_t frame, uint16_t *angle);     /* AS5047P answer: returns 0 if its parity or error bit is wrong */
#endif
