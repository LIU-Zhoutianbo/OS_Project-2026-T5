/*
 * safety.h — 兩個安全 thread
 *
 * 1) midline thread（最高優先權）每 SAFETY_PERIOD_MS 檢查：
 *      - 用估計位姿算出車體四角，取最靠近中線的一點
 *      - 進入 MIDLINE_WARN_MM：回報減速比例給 movement（safety_speed_scale）
 *      - 進入 MIDLINE_STOP_MM 且正在靠近：接管馬達 → 煞車 → 往遠離中線方向退 MIDLINE_BACKOFF_MM
 *      - 顏色感測器看到中線顏色（第二道防線，里程計誤差大時仍有效），並順便用它校正 y
 *
 * 2) game timer thread：pthread_cond_timedwait 等到 3 分鐘，時間到就
 *      設定 game_over 旗標 → 接管馬達 → 停止所有馬達。之後 HAL 拒絕任何 run 指令。
 */
#ifndef SAFETY_H
#define SAFETY_H

#include <stdbool.h>

int    safety_start(bool midline_enabled);
void   safety_stop(void);
double safety_speed_scale(int dir);   /* dir = +1 前進 / -1 倒車，回傳 0.25..1.0 */
int    safety_violation_count(void);

int  game_timer_start(int seconds);
void game_timer_stop(void);
int  game_time_left_ms(void);

#endif
