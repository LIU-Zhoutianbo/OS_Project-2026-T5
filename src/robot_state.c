#include "robot_state.h"
#include "common.h"

#include <errno.h>
#include <stdatomic.h>
#include <string.h>

static pthread_mutex_t   lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t    cond;
static sensor_snapshot_t snap;

static atomic_bool g_shutdown = false;
static atomic_bool g_game_over = false;

void state_init(void)
{
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);   /* timedwait 用單調時鐘 */
    pthread_cond_init(&cond, &a);
    pthread_condattr_destroy(&a);
    memset(&snap, 0, sizeof snap);
    snap.us_mm = -1;
}

void state_publish_sensors(const sensor_snapshot_t *s)
{
    pthread_mutex_lock(&lock);
    uint32_t seq = snap.seq + 1;
    snap = *s;
    snap.seq = seq;
    pthread_cond_broadcast(&cond);
    pthread_mutex_unlock(&lock);
}

void state_get_sensors(sensor_snapshot_t *out)
{
    pthread_mutex_lock(&lock);
    *out = snap;
    pthread_mutex_unlock(&lock);
}

bool state_wait_sensors(uint32_t last_seq, sensor_snapshot_t *out, unsigned timeout_ms)
{
    struct timespec deadline;
    clock_gettime(CLOCK_MONOTONIC, &deadline);
    timespec_add_ms(&deadline, timeout_ms);

    pthread_mutex_lock(&lock);
    while (snap.seq == last_seq && system_running()) {   /* while 迴圈防 spurious wakeup */
        if (pthread_cond_timedwait(&cond, &lock, &deadline) == ETIMEDOUT) break;
    }
    bool fresh = (snap.seq != last_seq);
    *out = snap;
    pthread_mutex_unlock(&lock);
    return fresh;
}

void state_wake_all(void)
{
    pthread_mutex_lock(&lock);
    pthread_cond_broadcast(&cond);
    pthread_mutex_unlock(&lock);
}

bool system_running(void)          { return !atomic_load(&g_shutdown); }
void system_request_shutdown(void) { atomic_store(&g_shutdown, true); }
bool game_is_over(void)            { return atomic_load(&g_game_over); }
void game_set_over(void)           { atomic_store(&g_game_over, true); }
