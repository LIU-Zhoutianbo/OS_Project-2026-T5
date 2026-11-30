/*
 * position.h — 位置估計 (x, y, θ)
 *
 * position thread 每收到一筆新的 sensor snapshot 就做一次 dead reckoning：
 *   距離 ds  ← 兩輪 tacho 增量平均（編碼器里程計）
 *   轉角 dθ  ← GYRO_WEIGHT * dθ_gyro + (1-GYRO_WEIGHT) * dθ_encoder（陀螺儀校正航向）
 *   x += ds·cos(θ + dθ/2),  y += ds·sin(θ + dθ/2)
 *
 * 累積誤差用兩種方式重新校正：
 *   position_align_wall()   倒車撞牆 → 航向與一個座標被「歸零」
 *   position_us_correct()   車頭對齊座標軸時，用超音波量前方牆距修正一個座標
 * 另外 safety 偵測到中線（顏色感測器）時也會呼叫 position_correct_axis() 修正 y。
 */
#ifndef POSITION_H
#define POSITION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    double   x, y;        /* mm */
    double   theta;       /* deg, [-180, 180)，逆時針為正，0 = +x */
    double   v;           /* mm/s，沿車頭方向，倒車為負 */
    double   omega;       /* deg/s */
    uint64_t t_ms;
} pose_t;

typedef enum { WALL_SOUTH, WALL_WEST, WALL_EAST } wall_t;   /* 我方半場的三面牆（北邊是中線） */

int    position_start(double x, double y, double theta_deg);
void   position_stop(void);
void   position_get(pose_t *p);
void   position_set(double x, double y, double theta_deg);
void   position_correct_axis(char axis, double value, double gain);   /* axis = 'x' / 'y' */
double position_heading_cont(void);   /* 連續（不 wrap）的航向，給 movement 做相對轉角控制 */

int position_align_wall(wall_t w);                    /* 0 = 成功 */
int position_us_correct(double gain, double *applied_mm);

#endif
