/*
 * hal.h — hardware abstraction layer
 *
 * The upper modules only call the functions here and never touch ev3dev-c directly.
 *   hal_ev3.c : real robot (ev3dev-c, sysfs)
 *   hal_sim.c : simulator (`make SIM=1`), so the thread logic can be tested on a laptop
 *
 * All functions are thread-safe (one mutex inside protects sysfs access).
 * Motor direction (the *_DIR values in config.h) is handled inside the HAL: a positive value seen by the upper layers always means
 * "forward / close / swing out".
 * After the game is over (game_is_over), the HAL refuses every run command and only allows stop.
 */
#ifndef HAL_H
#define HAL_H

#include <stdbool.h>

typedef enum { MOTOR_LEFT = 0, MOTOR_RIGHT, MOTOR_GRIPPER, MOTOR_LAUNCHER, MOTOR_COUNT } motor_id_t;
typedef enum { SENSOR_GYRO = 0, SENSOR_US, SENSOR_COLOR, SENSOR_TOUCH, SENSOR_COUNT } sensor_id_t;
typedef enum { STOP_COAST = 0, STOP_BRAKE, STOP_HOLD } stop_mode_t;

int         hal_init(void);          /* 0 = OK; fails if the two drive wheel motors are not found */
void        hal_shutdown(void);
const char *hal_backend_name(void);

bool hal_motor_present(motor_id_t m);
bool hal_sensor_present(sensor_id_t s);

int  hal_motor_run_forever(motor_id_t m, int speed);                          /* count/s */
int  hal_motor_run_to_abs(motor_id_t m, int pos, int speed, stop_mode_t end);
int  hal_motor_run_direct(motor_id_t m, int duty_pct);                      /* 2026-12-19: raw power -100..100 %, no speed regulation (fastest start) */
int  hal_motor_stop(motor_id_t m, stop_mode_t mode);
int  hal_motor_get_pos(motor_id_t m, int *pos);
int  hal_motor_reset_pos(motor_id_t m, int pos);
bool hal_motor_is_running(motor_id_t m);
int  hal_motor_max_speed(motor_id_t m);
void hal_stop_all(stop_mode_t mode);   /* always allowed, used when the game is over / in an emergency */

int  hal_gyro_read(int *deg_raw);      /* EV3 native unit: degrees, clockwise positive */
int  hal_gyro_recalibrate(void);       /* the robot must be standing still */
int  hal_us_read(int *mm);
int  hal_color_read(int *color);       /* COL-COLOR 0..7 */
int  hal_touch_read(bool *pressed);

#endif