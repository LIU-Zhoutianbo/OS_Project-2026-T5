#define _GNU_SOURCE
#include "common.h"
#include "config.h"

#include <errno.h>
#include <sched.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static pthread_mutex_t log_lock = PTHREAD_MUTEX_INITIALIZER;
static uint64_t t0_ms;

void common_init(void) { t0_ms = now_ms(); }

double log_time_s(void) { return (now_ms() - t0_ms) / 1000.0; }

field_side_t g_field_side = DEFAULT_FIELD_SIDE;

double field_x(double x_robot1)
{
    return g_field_side == SIDE_LEFT ? x_robot1 : FIELD_WIDTH_MM - x_robot1;
}

double field_theta(double th_robot1)
{
    return g_field_side == SIDE_LEFT ? th_robot1 : wrap_deg(180.0 - th_robot1);
}

const char *field_side_str(void)
{
    return g_field_side == SIDE_LEFT ? "LEFT (start area on our left, like Robot 1)"
                                     : "RIGHT (start area on our right, mirrored)";
}

uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

void sleep_ms(unsigned ms)
{
    struct timespec ts = { ms / 1000, (long)(ms % 1000) * 1000000L };
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) { }
}

double wrap_deg(double d)
{
    d = fmod(d + 180.0, 360.0);
    if (d < 0) d += 360.0;
    return d - 180.0;
}

double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
int    clampi(int v, int lo, int hi)          { return v < lo ? lo : (v > hi ? hi : v); }

void timespec_add_ms(struct timespec *ts, unsigned ms)
{
    ts->tv_sec  += ms / 1000;
    ts->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) { ts->tv_sec++; ts->tv_nsec -= 1000000000L; }
}

void periodic_init(struct timespec *next) { clock_gettime(CLOCK_MONOTONIC, next); }

void periodic_wait(struct timespec *next, unsigned period_ms)
{
    timespec_add_ms(next, period_ms);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next, NULL) == EINTR) { }
    /* 若落後太多（例如被搶佔），重新對齊，避免連續補跑 */
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    if (now.tv_sec > next->tv_sec + 1) *next = now;
}

int thread_start(pthread_t *th, void *(*fn)(void *), void *arg, int rt_prio, const char *name)
{
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    int rc = -1;
    if (rt_prio > 0) {
        struct sched_param sp = { .sched_priority = rt_prio };
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
        pthread_attr_setschedparam(&attr, &sp);
        rc = pthread_create(th, &attr, fn, arg);
        if (rc == EPERM)
            LOG("thread", "%s: no permission for SCHED_FIFO, using default scheduler", name);
    }
    if (rc != 0) rc = pthread_create(th, NULL, fn, arg);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        LOG("thread", "failed to create %s: %s", name, strerror(rc));
        return -1;
    }
#ifdef __GLIBC__
    pthread_setname_np(*th, name);   /* 用 `top -H` 或 `ps -L` 可以看到各 thread */
#endif
    return 0;
}

void log_msg(const char *tag, const char *fmt, ...)
{
    va_list ap;
    uint64_t t = now_ms() - t0_ms;
    pthread_mutex_lock(&log_lock);
    fprintf(stdout, "[%3llu.%03llu] %-8s ", (unsigned long long)(t / 1000),
            (unsigned long long)(t % 1000), tag);
    va_start(ap, fmt);
    vfprintf(stdout, fmt, ap);
    va_end(ap);
    fputc('\n', stdout);
    fflush(stdout);
    pthread_mutex_unlock(&log_lock);
}
