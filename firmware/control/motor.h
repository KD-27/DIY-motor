/* Closed-loop control of the DIY Motor: torque, speed and position.
 * The same code runs on the board (firmware/board) and in the simulation (sim/), so it touches no hardware.
 * Units: volts, amps (peak of one phase), Nm, radians, seconds. Positive is the direction in which the encoder counts up. */
#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>

#define MOTOR_HZ 20000              /* motor_step runs this often; the PWM runs at twice this */
#define ENCODER_COUNTS 16384

enum { MODE_OFF, MODE_TORQUE, MODE_SPEED, MODE_POSITION, MODE_CALIBRATE, MODE_FAULT };
enum { FAULT_NONE, FAULT_CURRENT, FAULT_SUPPLY, FAULT_ENCODER, FAULT_HOT, FAULT_DRIVER, FAULT_CALIBRATION, FAULT_NOT_CALIBRATED };

typedef struct {                    /* belongs to one board in one motor: do it again after swapping either */
    uint32_t valid;
    float current_zero[3];          /* processor counts at 0 A */
    float angle_zero;               /* electrical angle of the encoder's zero */
    float direction;                /* +1, or -1 if two motor wires are swapped */
    float wave[4];                  /* encoder error once and twice per turn: cos, sin, cos 2, sin 2 */
} motor_calibration_t;

typedef struct {                    /* measured once per step, all at the same moment except the angle */
    uint16_t current[3];            /* processor counts, 12 bit */
    uint16_t supply;                /* processor counts */
    uint16_t angle;                 /* encoder, 14 bit */
    uint8_t angle_ok;               /* its message arrived without errors */
    uint8_t driver_ok;              /* the driver chip reports no fault */
} motor_input_t;

typedef struct {                    /* must reach the transistors 0.75 steps after the currents were read */
    float duty[3];                  /* 0 to 1, share of time the upper transistor is on */
    uint8_t on;                     /* 0: all six transistors off */
} motor_output_t;

typedef struct {
    motor_calibration_t cal;
    int mode, fault;
    float torque_ref, speed_ref, position_ref;
    float inertia;                  /* rotor and load, kg m2: sets how firmly speed is held */
    float current_limit, accel_limit, speed_limit;
    /* state */
    int32_t turns;
    float angle, speed, position;   /* position counts whole turns too */
    float id, iq, vd, vq, iq_ref, id_ref, torque, supply;
    float int_d, int_q, int_speed, speed_cmd;
    float heat_share, push;         /* push: how fast the load changes the speed, rad/s2 */
    float duty[3];                  /* voltages in use while the currents were read */
    float sum[3], work[6], last_e, cal_from;
    uint32_t tick, cal_step, cal_tick, bad_angles, bad_currents, bad_sums;
    uint8_t started;
} motor_t;

void motor_init(motor_t *m);
void motor_step(motor_t *m, const motor_input_t *in, motor_output_t *out);
void motor_temperature(motor_t *m, float winding_C, float board_C);       /* call about 100 times a second */
void motor_off(motor_t *m);                                                /* also clears a fault */
int motor_torque(motor_t *m, float Nm);                                    /* these return 0 if the motor may not run */
int motor_speed(motor_t *m, float rad_s);
int motor_position(motor_t *m, float rad);
void motor_calibrate(motor_t *m);                                          /* shaft must be free: it turns forwards, back and forwards */
#endif
