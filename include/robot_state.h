/*
 * robot_state.h — thread 之間的共享狀態
 *
 *  - sensors thread 是 sensor_snapshot_t 唯一的寫入者 (producer)
 *  - position / safety / movement 是讀取者 (consumer)
 *  - 用一把 mutex 保護整個 snapshot（一次複製整包，保證讀到的是同一時間點的一致資料）
 *  - 用 condition variable 通知「有新資料了」，position thread 不用忙等 (busy wait)
 *  - 全域旗標（比賽結束 / 程式關閉）用 C11 atomic，任何 thread 都能無鎖讀取
 */
#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint64_t t_ms;
    uint32_t seq;            /* 每次更新 +1 */
    int      tacho_l;        /* 已套用方向，前進為正 */
    int      tacho_r;
    double   gyro_deg;       /* 已轉成逆時針為正，連續不 wrap */
    double   gyro_rate_dps;  /* 濾波後的角速度 */
    double   us_mm;          /* < 0 表示無效 */
    int      color;
    bool     touch;
    bool     gyro_ok, us_ok, color_ok, touch_ok;
} sensor_snapshot_t;

void state_init(void);
void state_publish_sensors(const sensor_snapshot_t *s);
void state_get_sensors(sensor_snapshot_t *out);
/* 等到 seq != last_seq 或逾時；回傳 true 表示拿到新資料 */
bool state_wait_sensors(uint32_t last_seq, sensor_snapshot_t *out, unsigned timeout_ms);
void state_wake_all(void);

/* ---- 全域旗標 ---- */
bool system_running(void);          /* false = Ctrl-C / 程式要結束了 */
void system_request_shutdown(void); /* async-signal-safe，可在 signal handler 呼叫 */
bool game_is_over(void);            /* 3 分鐘到 */
void game_set_over(void);

#endif
