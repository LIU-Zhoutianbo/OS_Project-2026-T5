/*
 * hal.h — 硬體抽象層
 *
 * 上層模組只呼叫這裡的函式，不直接碰 ev3dev-c。
 *   hal_ev3.c : 真機（ev3dev-c, sysfs）
 *   hal_sim.c : 模擬器（`make SIM=1`），在筆電上就能測 thread 邏輯
 *
 * 所有函式都是 thread-safe（內部一把 mutex 保護 sysfs 存取）。
 * 馬達的方向（config.h 的 *_DIR）在 HAL 內處理：上層看到的正值永遠是
 * 「前進 / 夾緊 / 揮出」。
 * 比賽結束 (game_is_over) 後，所有 run 指令都會被 HAL 拒絕，只允許 stop。
 */
#ifndef HAL_H
#define HAL_H

#include <stdbool.h>

typedef enum { MOTOR_LEFT = 0, MOTOR_RIGHT, MOTOR_GRIPPER, MOTOR_LAUNCHER, MOTOR_COUNT } motor_id_t;
typedef enum { SENSOR_GYRO = 0, SENSOR_US, SENSOR_COLOR, SENSOR_TOUCH, SENSOR_COUNT } sensor_id_t;
typedef enum { STOP_COAST = 0, STOP_BRAKE, STOP_HOLD } stop_mode_t;

int         hal_init(void);          /* 0 = OK；找不到兩個驅動輪馬達就失敗 */
void        hal_shutdown(void);
const char *hal_backend_name(void);

bool hal_motor_present(motor_id_t m);
bool hal_sensor_present(sensor_id_t s);

int  hal_motor_run_forever(motor_id_t m, int speed);                          /* count/s */
int  hal_motor_run_direct(motor_id_t m, int duty_pct);                        /* open loop, -100..100 %, no speed regulation: fastest acceleration */
int  hal_motor_run_to_abs(motor_id_t m, int pos, int speed, stop_mode_t end);
int  hal_motor_stop(motor_id_t m, stop_mode_t mode);
int  hal_motor_get_pos(motor_id_t m, int *pos);
int  hal_motor_reset_pos(motor_id_t m, int pos);
bool hal_motor_is_running(motor_id_t m);
int  hal_motor_max_speed(motor_id_t m);
void hal_stop_all(stop_mode_t mode);   /* 永遠允許，比賽結束 / 緊急時用 */

int  hal_gyro_read(int *deg_raw);      /* EV3 原生單位：度，順時針為正 */
int  hal_gyro_recalibrate(void);       /* 機器人必須靜止 */
int  hal_us_read(int *mm);
int  hal_color_read(int *color);       /* COL-COLOR 0..7 */
int  hal_touch_read(bool *pressed);

#endif
