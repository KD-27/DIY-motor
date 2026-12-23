/* Lets Python call the control code: see sim/motor_sim.py */
#include <stddef.h>
#include "../control/motor.c"
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif
API int host_size(void) { return sizeof(motor_t); }
API void host_init(motor_t *m) { motor_init(m); }
API void host_step(motor_t *m, const motor_input_t *in, motor_output_t *out) { motor_step(m, in, out); }
API void host_temperature(motor_t *m, float w, float b) { motor_temperature(m, w, b); }
API void host_off(motor_t *m) { motor_off(m); }
API int host_torque(motor_t *m, float v) { return motor_torque(m, v); }
API int host_speed(motor_t *m, float v) { return motor_speed(m, v); }
API int host_position(motor_t *m, float v) { return motor_position(m, v); }
API void host_calibrate(motor_t *m) { motor_calibrate(m); }
API float host_sine(float a) { return sine(a); }
API float host_angle_of(float y, float x) { return angle_of(y, x); }
API float host_root(float x) { return root(x); }
#include "../control/commands.c"
API int host_command(motor_t *m, const uint8_t *d, int n) { return command_receive(m, d, (uint8_t)n); }
API void host_watch(motor_t *m, uint32_t n) { command_watch(m, n); }
API void host_status(motor_t *m, uint8_t *d) { command_status(m, d); }
API float host_celsius(int n) { return sensor_celsius((uint16_t)n); }
API int host_encoder(int f, uint16_t *a) { return encoder_frame((uint16_t)f, a); }
