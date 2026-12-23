#include "commands.h"

int command_receive(motor_t *m, const uint8_t data[8], uint8_t length)
{
    union { uint32_t u; float f; } v;
    if (length != 8) return 0;
    v.u = (uint32_t)data[4] | (uint32_t)data[5] << 8 | (uint32_t)data[6] << 16 | (uint32_t)data[7] << 24;
    if ((v.u & 0x7f800000u) == 0x7f800000u) return 0;              /* not a number */
    if (v.f > 1e5f || v.f < -1e5f) return 0;
    switch (data[0]) {
    case MODE_OFF: motor_off(m); return 1;
    case MODE_TORQUE: return motor_torque(m, v.f);
    case MODE_SPEED: return motor_speed(m, v.f);
    case MODE_POSITION: return motor_position(m, v.f);
    case MODE_CALIBRATE: if (m->mode != MODE_OFF) return 0; motor_calibrate(m); return 1;
    case COMMAND_INERTIA:                         /* from half the bare rotor to 100 times it */
        if (m->mode != MODE_OFF || v.f < 5e-5f || v.f > 1e-2f) return 0;
        m->inertia = v.f;
        return 1;
    }
    return 0;
}

void command_watch(motor_t *m, uint32_t steps)
{
    if (steps > COMMAND_TIMEOUT && (m->mode == MODE_TORQUE || m->mode == MODE_SPEED || m->mode == MODE_POSITION)) motor_off(m);
}

static int16_t whole(float x)
{
    if (x > 32767) return 32767;
    if (x < -32768) return -32768;
    return (int16_t)(x < 0 ? x - 0.5f : x + 0.5f);
}

void command_status(const motor_t *m, uint8_t d[8])
{
    int16_t t = whole(m->torque * 1000), w = whole(m->speed * 50);
    uint16_t a = (uint16_t)(uint32_t)(m->angle * (65536 / 6.28318531f));
    int v = (int)(m->supply * 5 + 0.5f);
    d[0] = (uint8_t)(m->mode | m->fault << 4);
    d[1] = (uint8_t)(v > 255 ? 255 : v);
    d[2] = (uint8_t)t; d[3] = (uint8_t)((uint16_t)t >> 8);
    d[4] = (uint8_t)w; d[5] = (uint8_t)((uint16_t)w >> 8);
    d[6] = (uint8_t)a; d[7] = (uint8_t)(a >> 8);
}

float sensor_celsius(uint16_t counts)
{
    static const uint16_t at[] = { 3614, 3024, 2245, 1505, 955, 598, 381, 249, 167 };      /* every 20 C from -20 */
    if (counts > 3900 || counts < 100) return 200;
    if (counts >= at[0]) return -20;
    for (int i = 1; i < 9; i++)
        if (counts >= at[i]) return -20 + 20 * (i - (float)(counts - at[i]) / (at[i - 1] - at[i]));
    return 140;
}

int encoder_frame(uint16_t frame, uint16_t *angle)
{
    uint16_t p = frame;
    p ^= p >> 8; p ^= p >> 4; p ^= p >> 2; p ^= p >> 1;
    *angle = frame & 0x3fff;
    return !(p & 1) && !(frame & 0x4000);
}
