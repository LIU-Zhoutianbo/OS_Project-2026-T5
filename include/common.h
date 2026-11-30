/* common.h — 時間、角度、log、週期性 thread 工具 */
#ifndef COMMON_H
#define COMMON_H

#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include <time.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG2RAD(d) ((d) * (M_PI / 180.0))
#define RAD2DEG(r) ((r) * (180.0 / M_PI))

void     common_init(void);
uint64_t now_ms(void);                 /* CLOCK_MONOTONIC，不受系統時間調整影響 */
void     sleep_ms(unsigned ms);
double   wrap_deg(double d);           /* 正規化到 [-180, 180) */
double   clampd(double v, double lo, double hi);
int      clampi(int v, int lo, int hi);

/* 絕對時間的週期等待（clock_nanosleep + TIMER_ABSTIME），週期不會累積漂移 */
void periodic_init(struct timespec *next);
void periodic_wait(struct timespec *next, unsigned period_ms);
void timespec_add_ms(struct timespec *ts, unsigned ms);

/* 建立 thread，嘗試設定 SCHED_FIFO 優先權（需 root；失敗就用一般排程）並命名 */
int thread_start(pthread_t *th, void *(*fn)(void *), void *arg, int rt_prio, const char *name);

/* thread-safe log：多個 thread 同時印也不會交錯 */
void log_msg(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#define LOG(tag, ...) log_msg(tag, __VA_ARGS__)

#endif
