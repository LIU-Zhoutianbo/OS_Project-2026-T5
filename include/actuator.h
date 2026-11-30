/* actuator.h — 夾爪 / 投射臂共用的馬達小工具 */
#ifndef ACTUATOR_H
#define ACTUATOR_H

#include "hal.h"

/* 以固定速度轉到卡住（撞到機構極限）為止。回傳 0 = 卡住，-1 = 逾時/被中止 */
int motor_run_until_stall(motor_id_t m, int speed, unsigned timeout_ms);
/* 等 run_to_abs 完成（到位或卡住）。回傳 0 = 到位/停住，-1 = 逾時 */
int motor_wait_done(motor_id_t m, int target, unsigned timeout_ms);

#endif
