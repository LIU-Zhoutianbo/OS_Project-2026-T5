/* common.h — helpers for time, angles, logging and periodic threads */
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
uint64_t now_ms(void);                 /* CLOCK_MONOTONIC, not affected when the system time is changed */
double   log_time_s(void);             /* same time base as the seconds printed at the start of each LOG line */
void     sleep_ms(unsigned ms);
double   wrap_deg(double d);           /* normalise to [-180, 180) */
double   clampd(double v, double lo, double hi);
int      clampi(int v, int lo, int hi);

/* Which side we are on (the setting is in config.h, "Which side are we on").
 * main() sets it once before creating any thread; after that all threads only read it, so no mutex is needed. */
typedef enum { SIDE_LEFT = 0, SIDE_RIGHT = 1 } field_side_t;
extern field_side_t g_field_side;
double      field_x(double x_robot1);   /* x in Robot 1 view → our real x */
const char *field_side_str(void);
#define FX(x) field_x(x)
double      field_theta(double th_robot1);   /* angle in Robot 1 view → mirrored angle (0° ↔ 180°) */
#define FTH(th) field_theta(th)

/* Periodic wait on absolute time (clock_nanosleep + TIMER_ABSTIME), so the period does not drift over time */
void periodic_init(struct timespec *next);
void periodic_wait(struct timespec *next, unsigned period_ms);
void timespec_add_ms(struct timespec *ts, unsigned ms);

/* Create a thread, try to set SCHED_FIFO priority (needs root; if it fails, use normal scheduling) and give it a name */
int thread_start(pthread_t *th, void *(*fn)(void *), void *arg, int rt_prio, const char *name);

/* Thread-safe log: lines don't get mixed up even when several threads print at the same time */
void log_msg(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#define LOG(tag, ...) log_msg(tag, __VA_ARGS__)

#endif