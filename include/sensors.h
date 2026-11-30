/*
 * sensors.h — 感測器讀取 thread
 *
 * 一個 thread 以 SENSOR_PERIOD_MS (100 Hz) 讀取全部感測器與兩個驅動輪 tacho，
 * 打包成 sensor_snapshot_t 用 mutex 寫入共享狀態 (robot_state)，
 * 再 broadcast condition variable 通知 position thread。
 * 其他模組不直接讀硬體，只讀 snapshot → 只有一個 thread 碰感測器，沒有競爭。
 */
#ifndef SENSORS_H
#define SENSORS_H

#include "robot_state.h"

int  sensors_start(void);   /* 先校正陀螺儀（機器人要靜止），再啟動 thread */
void sensors_stop(void);    /* join thread */
void sensors_print(const sensor_snapshot_t *s);

#endif
