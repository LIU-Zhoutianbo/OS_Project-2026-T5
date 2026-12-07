/*
 * movement.h — 底盤運動
 *
 * 全部是阻塞式函式（呼叫的 thread 會等到動作完成），每 CONTROL_PERIOD_MS 跑一次控制迴圈：
 *   move_straight : 編碼器量距離 + 梯形速度曲線 + 陀螺儀航向保持 (PD)
 *   move_turn     : 原地轉，閉迴路用融合航向（陀螺儀為主）；沒陀螺儀時自動用編碼器
 *
 * 馬達仲裁 (arbitration)：
 *   一般情況由主程式 (strategy) 透過 drive_set() 控制輪子。
 *   safety thread 要接管時呼叫 drive_override_begin()，之後所有 drive_set() 都會被拒絕，
 *   進行中的 move_* 會在下一個控制週期回傳 MOVE_ABORT_SAFETY。
 *   檢查旗標 + 寫入馬達都在 drive_lock 內完成，所以不會有「safety 剛停車、
 *   movement 又把馬達打開」的 race condition。
 */
#ifndef MOVEMENT_H
#define MOVEMENT_H

#include <stdbool.h>
#include "hal.h"

typedef enum {
    MOVE_OK = 0,
    MOVE_ABORT_SAFETY,     /* safety thread 接管（靠近中線） */
    MOVE_ABORT_GAMEOVER,   /* 3 分鐘到 / 程式結束 */
    MOVE_STALLED,          /* 卡住（撞到東西） */
    MOVE_TIMEOUT,
    MOVE_BLOCKED,          /* blocked for BLOCK_ESCAPE_MS: backed off the other way, plan something else */
    MOVE_ERROR
} move_result_t;

const char *move_result_str(move_result_t r);

/* 低階 */
int  drive_set(int left, int right);       /* count/s，前進為正；被禁止時回傳 -1 */
void drive_stop(stop_mode_t mode);

/* 高階（阻塞） */
move_result_t move_straight(double mm, int max_speed);          /* mm < 0 倒車 */
move_result_t move_turn(double deg, int max_speed);             /* 正 = 逆時針（左轉） */
move_result_t move_turn_to(double abs_deg, int max_speed);      /* 轉到場地絕對角度 */
move_result_t move_goto(double x, double y, int speed, bool allow_reverse);
move_result_t move_until_stall(int speed, unsigned timeout_ms, double max_mm);  /* 撞牆用，卡住 = MOVE_OK；倒車時車尾觸碰按下 = MOVE_OK */

/* Like move_straight, but when something keeps blocking the way (fence, object, opponent) it keeps trying
 * for BLOCK_ESCAPE_MS, then backs off ESCAPE_BACKOFF_MM the other way and returns MOVE_BLOCKED. */
move_result_t move_straight_escape(double mm, int max_speed);
/* Would turning in place by deg swing any part of the robot outline into a fence? */
bool move_turn_clear(double deg);

/* 前方防撞（超音波）。預設開啟；靠近要夾的物體前請關掉，夾完再開 */
void move_set_front_guard(bool on);

/* safety 專用 */
void drive_override_begin(void);
void drive_override_force(int left, int right);
void drive_override_end(void);
bool drive_override_active(void);

#endif
