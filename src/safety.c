#include "safety.h"
#include "outline.h"
#include "movement.h"
#include "position.h"
#include "robot_state.h"
#include "hal.h"
#include "config.h"
#include "common.h"

#include <errno.h>
#include <stdatomic.h>

/* ======================= 中線監控 ======================= */

static pthread_t   mid_th;
static bool        mid_started;
static bool        mid_enabled;
static atomic_int  violations;

/* Largest y of any outline vertex = the point closest to the midline */
static double footprint_max_y(const pose_t *p)
{
    double c = cos(DEG2RAD(p->theta)), s = sin(DEG2RAD(p->theta)), m = -1e9;
    for (int i = 0; i < ROBOT_OUTLINE_N; i++)
        m = fmax(m, p->y + ROBOT_OUTLINE[i][0] * s + ROBOT_OUTLINE[i][1] * c);
    m = fmax(m, p->y + ROBOT_FRONT_MM * s);          /* always assume the claw is closed: the worst case */
    return m;
}

double safety_speed_scale(int dir)
{
    if (!mid_enabled) return 1.0;
    pose_t p;
    position_get(&p);
    bool toward = dir * sin(DEG2RAD(p.theta)) > 0.1;   /* 這個方向會讓 y 變大 */
    if (!toward) return 1.0;
    double dist = MIDLINE_Y_MM - footprint_max_y(&p);
    if (dist >= MIDLINE_WARN_MM) return 1.0;
    double k = (dist - MIDLINE_STOP_MM) / (MIDLINE_WARN_MM - MIDLINE_STOP_MM);
    return clampd(0.25 + 0.75 * k, 0.25, 1.0);
}

int safety_violation_count(void) { return atomic_load(&violations); }

/* 接管馬達，往遠離中線方向退 MIDLINE_BACKOFF_MM */
static void back_off(const pose_t *p, const char *why)
{
    atomic_fetch_add(&violations, 1);
    drive_override_begin();   /* 從這一刻起 movement 的指令全部無效 */
    LOG("SAFETY", "%s at x=%.0f y=%.0f th=%.0f -> stop & back off", why, p->x, p->y, p->theta);

    int dir = sin(DEG2RAD(p->theta)) >= 0 ? -1 : +1;   /* 車頭朝中線就倒車，背對就前進 */
    sensor_snapshot_t s;
    state_get_sensors(&s);
    int l0 = s.tacho_l, r0 = s.tacho_r;
    sleep_ms(80);                                       /* 先讓車停穩 */
    uint64_t t0 = now_ms();
    while (system_running() && !game_is_over() && now_ms() - t0 < 1500) {
        drive_override_force(dir * BACKOFF_SPEED, dir * BACKOFF_SPEED);
        state_get_sensors(&s);
        double moved = fabs(((s.tacho_l - l0) + (s.tacho_r - r0)) * 0.5 * MM_PER_COUNT);
        if (moved >= MIDLINE_BACKOFF_MM) break;
        sleep_ms(SAFETY_PERIOD_MS);
    }
    drive_override_end();     /* 停車並把控制權還給 movement */
}

static void *midline_thread(void *arg)
{
    (void)arg;
    struct timespec next;
    periodic_init(&next);
    uint64_t cooldown_until = 0;

    while (system_running() && !game_is_over()) {
        pose_t p;
        sensor_snapshot_t s;
        position_get(&p);
        state_get_sensors(&s);

        double dist = MIDLINE_Y_MM - footprint_max_y(&p);
        double vy = p.v * sin(DEG2RAD(p.theta));          /* 往中線方向的速度 */
        bool approaching = vy > 5.0;
        uint64_t now = now_ms();

        /* 第二道防線：顏色感測器。只在里程計也認為接近中線時才相信它 */
        bool line_seen = USE_COLOR_MIDLINE && s.color_ok && s.color == MIDLINE_COLOR &&
                         dist < COLOR_PLAUSIBLE_MM;
        if (line_seen && fabs(sin(DEG2RAD(p.theta))) > 0.5) {
            /* 感測器就在中線上 → 反推輪軸的 y，順便修正累積誤差 */
            double y_axle = MIDLINE_Y_MM - COLOR_OFFSET_MM * sin(DEG2RAD(p.theta));
            position_correct_axis('y', y_axle, 0.8);
        }

        if (now >= cooldown_until || dist < MIDLINE_STOP_MM / 2) {
            if (line_seen && approaching) {
                back_off(&p, "midline color detected");
                cooldown_until = now_ms() + 300;
            } else if (dist < MIDLINE_STOP_MM && (approaching || dist < MIDLINE_STOP_MM / 2)) {
                back_off(&p, "too close to midline (odometry)");
                cooldown_until = now_ms() + 300;
            }
        }
        periodic_wait(&next, SAFETY_PERIOD_MS);
    }
    return NULL;
}

int safety_start(bool midline_enabled)
{
    mid_enabled = midline_enabled;
    if (!midline_enabled) { LOG("SAFETY", "midline guard DISABLED (test mode)"); return 0; }
    if (thread_start(&mid_th, midline_thread, NULL, 60, "midline") != 0) return -1;
    mid_started = true;
    return 0;
}

void safety_stop(void)
{
    if (mid_started) pthread_join(mid_th, NULL);
    mid_started = false;
}

/* ======================= 3 分鐘計時器 ======================= */

static pthread_t       timer_th;
static bool            timer_started;
static pthread_mutex_t timer_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  timer_cond;
static bool            timer_cancel;
static struct timespec deadline;
static uint64_t        deadline_ms;

static void *timer_thread(void *arg)
{
    (void)arg;
    bool expired = false;
    pthread_mutex_lock(&timer_lock);
    while (!timer_cancel) {
        /* 每 30 秒醒來印剩餘時間，否則一路睡到 deadline（不佔 CPU） */
        struct timespec wake;
        clock_gettime(CLOCK_MONOTONIC, &wake);
        timespec_add_ms(&wake, 30000);
        if (wake.tv_sec > deadline.tv_sec ||
            (wake.tv_sec == deadline.tv_sec && wake.tv_nsec > deadline.tv_nsec))
            wake = deadline;
        int rc = pthread_cond_timedwait(&timer_cond, &timer_lock, &wake);
        if (now_ms() >= deadline_ms) { expired = !timer_cancel; break; }
        if (rc == ETIMEDOUT) LOG("timer", "%llu s left", (unsigned long long)((deadline_ms - now_ms()) / 1000));
    }
    pthread_mutex_unlock(&timer_lock);

    if (expired) {
        game_set_over();            /* 1. 旗標：所有 move_* / HAL run 立即失效 */
        drive_override_begin();     /* 2. 接管驅動輪並煞車 */
        hal_stop_all(STOP_BRAKE);   /* 3. 夾爪、投射臂也停 */
        LOG("timer", "=== TIME UP — all motors stopped ===");
        state_wake_all();
        sleep_ms(300);
        hal_stop_all(STOP_COAST);   /* 放掉 HOLD 出力 */
    }
    return NULL;
}

int game_timer_start(int seconds)
{
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&timer_cond, &a);
    pthread_condattr_destroy(&a);

    clock_gettime(CLOCK_MONOTONIC, &deadline);
    timespec_add_ms(&deadline, (unsigned)seconds * 1000u);
    deadline_ms = now_ms() + (uint64_t)seconds * 1000u;
    timer_cancel = false;
    if (thread_start(&timer_th, timer_thread, NULL, 55, "gametimer") != 0) return -1;
    timer_started = true;
    LOG("timer", "game started, %d s", seconds);
    return 0;
}

void game_timer_stop(void)
{
    if (!timer_started) return;
    pthread_mutex_lock(&timer_lock);
    timer_cancel = true;
    pthread_cond_signal(&timer_cond);
    pthread_mutex_unlock(&timer_lock);
    pthread_join(timer_th, NULL);
    timer_started = false;
}

int game_time_left_ms(void)
{
    if (!timer_started) return 0;
    int64_t left = (int64_t)deadline_ms - (int64_t)now_ms();
    return left > 0 ? (int)left : 0;
}
