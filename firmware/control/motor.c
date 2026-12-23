#include "motor.h"

/* Motor, from sim/results */
#define POLE_PAIRS 7
#define R_PHASE 0.1076f
#define L_PHASE 0.1212e-3f
#define FLUX 6.232e-3f
#define KT (1.5f * POLE_PAIRS * FLUX)            /* Nm per amp */
#define ROTOR_INERTIA 1.04e-4f

/* Board, from pcb/driver/sizing.py */
#define AMPS_PER_COUNT (3.3f / 4096 / (20 * 5e-3f))
#define VOLTS_PER_COUNT (3.3f / 4096 * 11)
#define DUTY_READ 0.915f                          /* up to here the pause is long enough (2.1 us) to read a phase's current */
#define DUTY_MAX 0.95f                            /* above it, that phase's current is worked out from the other two */

/* Limits */
#define AMPS_MAX 8.0f
#define AMPS_TRIP 12.0f
#define SUPPLY_LOW 10.0f
#define SUPPLY_HIGH 30.0f
/* A power supply cannot take braking energy back. So the motor only brakes as hard as its own windings can turn into heat,
 * using extra current that makes no torque. Should the supply voltage still climb, braking fades out. */
#define BRAKE_FROM 26.0f
#define BRAKE_TO 28.0f
#define PLAN_SHARE 0.7f                           /* moves are planned with this share of the braking power */

/* How fast each loop answers, rad/s */
#define W_CURRENT 6283.0f                         /* 1000 Hz */
#define W_ANGLE 600.0f
#define W_SPEED 220.0f                            /* 35 Hz */
#define W_POSITION 45.0f                          /* 7 Hz */

#ifndef LOAD_SHARE
#define LOAD_SHARE 0.7f
#endif

#define T (1.0f / MOTOR_HZ)
#define PI 3.14159265f
#define TAU 6.28318531f
#define SQRT3 1.73205081f
#define ANGLE_AGE (T - 1.8e-6f)                   /* the encoder's answer was measured one message ago */
#define VOLTAGE_LATER (1.25f * T)                 /* new voltages start 0.75 steps after the currents were read and act for one step */
#define CAL_AMPS 5.0f

static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
static float absf(float x) { return x < 0 ? -x : x; }

static float wrap(float a)
{
    a -= TAU * (float)(int32_t)(a / TAU);
    if (a > PI) a -= TAU;
    if (a < -PI) a += TAU;
    return a;
}

static float root(float x)                        /* square root by Newton's method; x >= 0 */
{
    union { float f; uint32_t u; } g = { x };
    if (x < 1e-12f) return 0;
    g.u = 0x1fbd1df5u + (g.u >> 1);
    for (int i = 0; i < 3; i++) g.f = 0.5f * (g.f + x / g.f);
    return g.f;
}

static float cube_root(float x)                   /* x >= 0 */
{
    union { float f; uint32_t u; } g = { x };
    if (x < 1e-12f) return 0;
    g.u = 0x2a5137a0u + g.u / 3;
    for (int i = 0; i < 3; i++) g.f = (2 * g.f + x / (g.f * g.f)) / 3;
    return g.f;
}

static float sine(float a)                        /* error below 4e-6 */
{
    a = wrap(a);
    if (a > PI / 2) a = PI - a;
    if (a < -PI / 2) a = -PI - a;
    float s = a * a;
    return a * (1 + s * (-0.16666667f + s * (8.3333310e-3f + s * (-1.9840874e-4f + s * 2.7525562e-6f))));
}
static float cosine(float a) { return sine(wrap(a) + PI / 2); }

static float angle_of(float y, float x)           /* atan2, error below 1e-4 */
{
    float ax = absf(x), ay = absf(y), big = ax > ay ? ax : ay, small = ax > ay ? ay : ax;
    if (big < 1e-20f) return 0;
    float r = small / big, s = r * r;
    float a = r * (0.99999611f + s * (-0.33317376f + s * (0.19807869f + s * (-0.13233510f + s * (0.07962632f + s * (-0.03360627f + s * 0.00681241f))))));
    if (ay > ax) a = PI / 2 - a;
    if (x < 0) a = PI - a;
    return y < 0 ? -a : a;
}

static void stop(motor_t *m, int mode, int fault)
{
    m->mode = mode;
    m->fault = fault;
    m->int_d = m->int_q = m->int_speed = 0;
    m->iq_ref = m->id_ref = m->torque_ref = m->vd = m->vq = m->torque = 0;
    m->bad_currents = m->bad_sums = 0;
}

void motor_init(motor_t *m)
{
    uint8_t *p = (uint8_t *)m;
    for (uint32_t i = 0; i < sizeof *m; i++) p[i] = 0;
    m->inertia = ROTOR_INERTIA;
    m->current_limit = AMPS_MAX;
    m->speed_limit = 300;
    m->accel_limit = 3000;
    m->heat_share = 1;
    m->supply = 24;
    m->cal.direction = 1;
}

void motor_off(motor_t *m) { stop(m, MODE_OFF, FAULT_NONE); m->bad_angles = 0; }

static int enter(motor_t *m, int mode)
{
    if (m->mode == MODE_FAULT || m->mode == MODE_CALIBRATE) return 0;
    if (!m->cal.valid) { stop(m, MODE_FAULT, FAULT_NOT_CALIBRATED); return 0; }
    if (m->mode != mode) {                        /* take over from the present speed and torque without a jump */
        m->speed_cmd = m->speed;
        if (m->mode == MODE_OFF) m->int_speed = 0;
        else if (m->mode == MODE_TORQUE) m->int_speed = m->iq_ref * KT;
        m->mode = mode;
    }
    return 1;
}

int motor_torque(motor_t *m, float Nm) { if (!enter(m, MODE_TORQUE)) return 0; m->torque_ref = Nm; return 1; }
int motor_speed(motor_t *m, float w) { if (!enter(m, MODE_SPEED)) return 0; m->speed_ref = clampf(w, -m->speed_limit, m->speed_limit); return 1; }
int motor_position(motor_t *m, float rad) { if (!enter(m, MODE_POSITION)) return 0; m->position_ref = rad; return 1; }

void motor_calibrate(motor_t *m)
{
    stop(m, MODE_CALIBRATE, FAULT_NONE);
    m->cal_step = m->cal_tick = 0;
    m->cal.valid = 0;
    for (int i = 0; i < 3; i++) m->sum[i] = 0;
}

void motor_temperature(motor_t *m, float winding, float board)
{
    float a = (120 - winding) / 10, b = (125 - board) / 10;      /* full current until 10 C below each limit */
    m->heat_share = clampf(a < b ? a : b, 0, 1);
    if (winding > 130 || board > 135) stop(m, MODE_FAULT, FAULT_HOT);
}

/* Follows the encoder and works out speed. A missing answer is bridged with the last speed. */
static void follow(motor_t *m, const motor_input_t *in)
{
    float raw = in->angle * (TAU / ENCODER_COUNTS), e = 0;
    if (in->angle_ok) {
        float c = cosine(raw), s = sine(raw);
        if (m->cal.valid)
            raw += m->cal.wave[0] * c + m->cal.wave[1] * s + m->cal.wave[2] * (c * c - s * s) + m->cal.wave[3] * 2 * s * c;
        if (!m->started) { m->angle = raw; m->speed = m->push = 0; m->started = 1; }
    }
    m->angle += m->speed * T;
    m->speed += (m->torque / m->inertia + m->push) * T;        /* what the motor's own torque and the load do to it, so the estimate does not lag */
    if (in->angle_ok) {
        e = wrap(raw - m->angle);
        if (absf(e) > 0.35f && m->mode != MODE_OFF) { m->bad_angles += 4; e = 0; }      /* no shaft can jump 20 degrees in 50 us */
        else if (m->bad_angles) m->bad_angles--;
        m->angle += 3 * W_ANGLE * T * e;
        m->speed += 3 * W_ANGLE * W_ANGLE * T * e;
        m->push += W_ANGLE * W_ANGLE * W_ANGLE * T * e;
    } else m->bad_angles += 2;
    if (m->bad_angles > 20) { m->started = 0; m->bad_angles = 0; if (m->mode != MODE_OFF) stop(m, MODE_FAULT, FAULT_ENCODER); }
    while (m->angle >= TAU) { m->angle -= TAU; m->turns++; }
    while (m->angle < 0) { m->angle += TAU; m->turns--; }
    m->position = m->turns * TAU + m->angle;
}

/* Speed and position loops: give a torque */
static float outer(motor_t *m)
{
    const float dt = T;
    float amps = m->current_limit * m->heat_share, most = amps * KT;
    float burn = 1.5f * R_PHASE * amps * amps, w = absf(m->speed), brake_most = most;
    if (burn < most * w) brake_most = burn / w;
    float hi = m->speed < 0 ? brake_most : most, lo = m->speed > 0 ? -brake_most : -most;
    if (m->mode == MODE_TORQUE) return clampf(m->torque_ref, lo, hi);
    float top = m->accel_limit, can = 0.6f * AMPS_MAX * KT / m->inertia, goal, want;
    if (top > can) top = can;
    if (m->mode == MODE_POSITION) {               /* never faster than it can still brake */
        int32_t t = (int32_t)(m->position_ref / TAU);
        float e = (t - m->turns) * TAU + ((m->position_ref - t * TAU) - m->angle);
        float linear = W_POSITION * absf(e), brake = root(2 * 0.7f * top * absf(e) + 0.25f * (top / W_POSITION) * (top / W_POSITION)) - 0.5f * top / W_POSITION;
        goal = linear < brake ? linear : brake;
        float gentle = cube_root(3 * PLAN_SHARE * burn / m->inertia * absf(e));
        if (goal > gentle) goal = gentle;
        if (goal > m->speed_limit) goal = m->speed_limit;
        if (e < 0) goal = -goal;
    } else goal = m->speed_ref;
    float before = m->speed_cmd;
    m->speed_cmd = clampf(goal, before - top * dt, before + top * dt);
    m->speed_cmd = clampf(m->speed_cmd, m->speed - most / (m->inertia * W_SPEED), m->speed + most / (m->inertia * W_SPEED));      /* do not run ahead of the motor */
    float push = m->inertia * (m->speed_cmd - before) / dt;                  /* torque the planned change needs */
    if (m->mode == MODE_POSITION) push = 0;       /* noise in the position would shake it */
    float e = m->speed_cmd - m->speed, k = m->inertia * W_SPEED;
    want = push + k * e + m->int_speed - LOAD_SHARE * m->inertia * m->push;       /* cancels most of the load at once; the sum does the rest */
    float got = clampf(want, lo, hi);
    if (got == want || e * want < 0) m->int_speed += k * W_SPEED / 5 * dt * e;
    m->int_speed = clampf(m->int_speed, -most, most);
    return got;
}

/* Voltages to duty cycles. Shifts all three down when needed, so the lower transistors stay on long enough to read the currents. */
static void modulate(motor_t *m, float th, motor_output_t *out)
{
    float c = cosine(th), s = sine(th), a = m->vd * c - m->vq * s, b = m->vd * s + m->vq * c, v[3];
    v[0] = a; v[1] = -0.5f * a + SQRT3 / 2 * b; v[2] = -0.5f * a - SQRT3 / 2 * b;
    float hi = v[0], lo = v[0];
    for (int i = 1; i < 3; i++) { if (v[i] > hi) hi = v[i]; if (v[i] < lo) lo = v[i]; }
    float shift = 0.5f - 0.5f * (hi + lo) / m->supply;
    if (hi / m->supply + shift > DUTY_READ) shift = DUTY_READ - hi / m->supply;
    if (lo / m->supply + shift < 0) shift = -lo / m->supply;                 /* so never more than one phase is above DUTY_READ */
    for (int i = 0; i < 3; i++) out->duty[i] = m->duty[i] = clampf(v[i] / m->supply + shift, 0, DUTY_MAX);
}

static void calibrate_done(motor_t *m)
{
    float n = 2.0f * POLE_PAIRS * 4096;           /* samples in both sweeps */
    m->cal.angle_zero = angle_of(m->work[1], m->work[0]);
    for (int i = 0; i < 4; i++) m->cal.wave[i] = m->cal.direction * 2 * m->work[2 + i] / n / POLE_PAIRS;
    float worst = 0;
    for (int i = 0; i < 4; i++) worst += absf(m->cal.wave[i]);
    if (worst > 0.12f) { stop(m, MODE_FAULT, FAULT_CALIBRATION); return; }   /* over 7 degrees: magnet loose or shaft held */
    m->cal.valid = 1;
    stop(m, MODE_OFF, FAULT_NONE);
}

/* Pulls the rotor round with a slowly turning field and compares the encoder with it. Returns the field's angle. */
static float calibrate(motor_t *m, const motor_input_t *in)
{
    enum { ZERO = MOTOR_HZ / 5, RISE = MOTOR_HZ / 2, PER = 4096 };
    const uint32_t sweep = (uint32_t)POLE_PAIRS * PER;
    float e = 0, raw = in->angle * (TAU / ENCODER_COUNTS);
    uint32_t t = m->cal_tick++;
    if (m->cal_step == 0) {                       /* currents at rest */
        for (int i = 0; i < 3; i++) m->sum[i] += in->current[i];
        if (t + 1 == ZERO) {
            for (int i = 0; i < 3; i++) {
                m->cal.current_zero[i] = m->sum[i] / ZERO;
                if (absf(m->cal.current_zero[i] - 2048) > 200) { stop(m, MODE_FAULT, FAULT_CALIBRATION); return 0; }
            }
            m->cal_step = 1; m->cal_tick = 0;
            for (int i = 0; i < 6; i++) m->work[i] = 0;
        }
        return 0;
    }
    if (m->cal_step == 1) {                       /* pull to the start, a quarter turn of the field at a time so it cannot stick */
        m->id_ref = CAL_AMPS * clampf(t / (float)(RISE / 2), 0, 1);
        e = t < RISE ? -PI / 2 * (1 - t / (float)RISE) : 0;
        if (t == 2 * RISE) { m->cal_step = 2; m->cal_tick = 0; m->cal_from = m->position; }
        return e;
    }
    e = t * (TAU / PER);
    if (m->cal_step == 2 && t == sweep) {         /* one whole turn forward: which way did the encoder go? */
        float moved = m->position - m->cal_from;
        if (absf(absf(moved) - TAU) > 0.35f) { stop(m, MODE_FAULT, FAULT_CALIBRATION); return 0; }
        m->cal.direction = moved > 0 ? 1 : -1;
        for (int i = 0; i < 6; i++) m->work[i] = 0;
        m->cal_step = 3; m->cal_tick = 0;
        return 0;
    }
    if (m->cal_step == 2) return wrap(e);
    /* step 3 and 4: once back, once forward, measuring. Friction pulls opposite ways, so it cancels. */
    if (m->cal_step == 3) e = -e;
    float field = wrap(e), off = wrap(field - m->cal.direction * POLE_PAIRS * raw), c = cosine(raw), s = sine(raw);
    if (t == 0 && m->cal_step == 3) m->last_e = off;
    m->last_e += wrap(off - m->last_e);           /* unbroken, so its waves can be measured */
    m->work[0] += cosine(off); m->work[1] += sine(off);
    m->work[2] += m->last_e * c; m->work[3] += m->last_e * s;
    m->work[4] += m->last_e * (c * c - s * s); m->work[5] += m->last_e * 2 * s * c;
    if (t + 1 == sweep) { if (m->cal_step == 3) { m->cal_step = 4; m->cal_tick = 0; } else calibrate_done(m); }
    return field;
}

void motor_step(motor_t *m, const motor_input_t *in, motor_output_t *out)
{
    float i[3], th;
    m->tick++;
    out->on = 0;
    out->duty[0] = out->duty[1] = out->duty[2] = 0;
    m->supply += 0.3f * (in->supply * VOLTS_PER_COUNT - m->supply);
    follow(m, in);

    for (int k = 0; k < 3; k++) i[k] = (in->current[k] - (m->cal.valid || m->cal_step ? m->cal.current_zero[k] : 2048.0f)) * AMPS_PER_COUNT;
    for (int k = 0; k < 3; k++) if (m->duty[k] > DUTY_READ + 1e-3f) i[k] = -i[(k + 1) % 3] - i[(k + 2) % 3];
    m->duty[0] = m->duty[1] = m->duty[2] = 0;     /* set again below while running */
    if (m->mode == MODE_OFF || m->mode == MODE_FAULT) return;
    if (!in->driver_ok) { stop(m, MODE_FAULT, FAULT_DRIVER); return; }
    if (m->supply < SUPPLY_LOW || m->supply > SUPPLY_HIGH) { stop(m, MODE_FAULT, FAULT_SUPPLY); return; }
    if (absf(i[0]) > AMPS_TRIP || absf(i[1]) > AMPS_TRIP || absf(i[2]) > AMPS_TRIP) {
        if (++m->bad_currents > 2) { stop(m, MODE_FAULT, FAULT_CURRENT); return; }
    } else m->bad_currents = 0;

    float mean = (i[0] + i[1] + i[2]) / 3;        /* the three always add up to zero: what is left is measuring error */
    if (m->cal.valid && absf(mean) > 0.8f) {      /* a current sensor has failed */
        if (++m->bad_sums > 20) { stop(m, MODE_FAULT, FAULT_CURRENT); return; }
    } else m->bad_sums = 0;
    float a = i[0] - mean, b = (i[1] - i[2]) / SQRT3;
    float dir = m->cal.direction, we = 0;
    if (m->mode == MODE_CALIBRATE) {
        th = calibrate(m, in);
        if (m->mode != MODE_CALIBRATE) return;
        m->iq_ref = 0;
        if (m->cal_step == 0) return;
    } else {
        we = dir * POLE_PAIRS * m->speed;
        th = dir * POLE_PAIRS * m->angle + m->cal.angle_zero + we * ANGLE_AGE;
        m->iq_ref = dir * outer(m) / KT;
        m->id_ref = 0;
        if (m->iq_ref * we < 0) {
            m->iq_ref *= clampf((BRAKE_TO - m->supply) / (BRAKE_TO - BRAKE_FROM), 0, 1);
            float extra = FLUX / R_PHASE * absf(m->iq_ref * we) - m->iq_ref * m->iq_ref;       /* A2 still missing to burn it all */
            if (extra > 0) m->id_ref = -root(extra);
        }
    }
    float c = cosine(th), s = sine(th);
    m->id = a * c + b * s;
    m->iq = b * c - a * s;
    m->torque = dir * KT * m->iq;

    const float kp = L_PHASE * W_CURRENT, ki = R_PHASE * W_CURRENT * T;
    float ed = m->id_ref - m->id, eq = m->iq_ref - m->iq;
    m->int_d += ki * ed;
    m->int_q += ki * eq;
    float vd = kp * ed + m->int_d - we * L_PHASE * m->iq, vq = kp * eq + m->int_q + we * (L_PHASE * m->id + FLUX);
    float room = DUTY_MAX * m->supply / SQRT3, size = root(vd * vd + vq * vq);
    if (size > room) {                            /* out of voltage: keep the direction and stop the sums from growing */
        float k = room / size;
        m->int_d += 0.5f * (vd * k - vd);
        m->int_q += 0.5f * (vq * k - vq);
        vd *= k;
        vq *= k;
    }
    m->vd = vd;
    m->vq = vq;
    modulate(m, th + we * VOLTAGE_LATER, out);         /* where the rotor will be when this voltage acts */
    out->on = 1;
}
