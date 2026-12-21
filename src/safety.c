#include "safety.h"
#include "movement.h"
#include "position.h"
#include "robot_state.h"
#include "hal.h"
#include "config.h"
#include "common.h"

#include <errno.h>
#include <stdatomic.h>

/* ======================= Middle-line monitoring ======================= */

static pthread_t   mid_th;
static bool        mid_started;
static bool        mid_enabled;
static atomic_int  violations;
/* 2026-12-12: the rules only say the axle centre must not cross the middle line (the claws may), so only the estimated axle centre y is checked.
 * Returns how far the axle centre still is from the middle line (mm, smaller = more dangerous). */
/* 2026-12-19 (Felix): the outer edge of the wheels must not touch the middle line either. How far the wheels reach toward the line
 * depends on the heading: facing the line = wheel radius (28 mm), side-on = half the outer wheel width (WHEEL_OUTER_HALF_MM).
 * So this now returns the distance from the nearest wheel edge to the middle line (the name is kept). */
static double axle_to_midline(const pose_t *p)
{
    double th = DEG2RAD(p->theta);
    double reach = fabs(sin(th)) * WHEEL_DIAMETER_MM / 2.0 + fabs(cos(th)) * WHEEL_OUTER_HALF_MM;
    return MIDLINE_Y_MM - p->y - reach;
}

double safety_speed_scale(int dir)
{
    if (!mid_enabled) return 1.0;
    pose_t p;
    position_get(&p);
    bool toward = dir * sin(DEG2RAD(p.theta)) > 0.1;   /* moving in this direction makes y bigger */
    if (!toward) return 1.0;
    double dist = axle_to_midline(&p);
    if (dist >= MIDLINE_AXLE_WARN_MM) return 1.0;
    double k = (dist - MIDLINE_AXLE_STOP_MM) / (MIDLINE_AXLE_WARN_MM - MIDLINE_AXLE_STOP_MM);
    return clampd(0.25 + 0.75 * k, 0.25, 1.0);
}

int safety_violation_count(void) { return atomic_load(&violations); }

/* take over the motors, back off MIDLINE_BACKOFF_MM away from the middle line */
static void back_off(const pose_t *p, const char *why)
{
    atomic_fetch_add(&violations, 1);
    drive_override_begin();   /* from this moment every movement command is ignored */
    LOG("SAFETY", "%s at x=%.0f y=%.0f th=%.0f -> stop & back off", why, p->x, p->y, p->theta);

    int dir = sin(DEG2RAD(p->theta)) >= 0 ? -1 : +1;   /* front facing the middle line → reverse; back facing it → drive forward */
    sensor_snapshot_t s;
    state_get_sensors(&s);
    int l0 = s.tacho_l, r0 = s.tacho_r;
    sleep_ms(80);                                       /* first let the robot stop completely */
    uint64_t t0 = now_ms();
    while (system_running() && !game_is_over() && now_ms() - t0 < 1500) {
        drive_override_force(dir * BACKOFF_SPEED, dir * BACKOFF_SPEED);
        state_get_sensors(&s);
        double moved = fabs(((s.tacho_l - l0) + (s.tacho_r - r0)) * 0.5 * MM_PER_COUNT);
        if (moved >= MIDLINE_BACKOFF_MM) break;
        sleep_ms(SAFETY_PERIOD_MS);
    }
    drive_override_end();     /* stop and give control back to movement */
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

        double vy = p.v * sin(DEG2RAD(p.theta));          /* speed toward the middle line */
        bool approaching = vy > 5.0;
        uint64_t now = now_ms();

        /* the colour sensor is COLOR_OFFSET_MM in front of the axle, so it always reaches the middle line before the axle. When it sees the line there is no need to stop (the axle is still behind);
         * instead, work back to the axle's y and correct the odometry error, so the axle check below is more accurate. Only trust it when the odometry also says the sensor is near the middle line. */
        double color_y = p.y + COLOR_OFFSET_MM * sin(DEG2RAD(p.theta));
        bool line_seen = USE_COLOR_MIDLINE && s.color_ok && s.color == MIDLINE_COLOR &&
                         MIDLINE_Y_MM - color_y < COLOR_PLAUSIBLE_MM;
        if (line_seen && fabs(sin(DEG2RAD(p.theta))) > 0.5) {
            double y_axle = MIDLINE_Y_MM - COLOR_OFFSET_MM * sin(DEG2RAD(p.theta));
            position_correct_axis('y', y_axle, 0.8);
            position_get(&p);
        }

        drive_stand_watch();

        double dist = axle_to_midline(&p);
        if (now >= cooldown_until || dist < MIDLINE_AXLE_STOP_MM / 2) {
            if (dist < MIDLINE_AXLE_STOP_MM && (approaching || dist < MIDLINE_AXLE_STOP_MM / 2)) {
                back_off(&p, "axle too close to midline");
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

/* ======================= 3-minute timer ======================= */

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
        /* wake up every 30 s to print the time left, otherwise sleep until the deadline (uses no CPU) */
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
        game_set_over();            /* 1. flag: every move_* / HAL run stops working at once */
        drive_override_begin();     /* 2. take over the drive wheels and brake */
        hal_stop_all(STOP_BRAKE);   /* 3. stop the gripper and launcher arm too */
        LOG("timer", "=== TIME UP — all motors stopped ===");
        state_wake_all();
        sleep_ms(300);
        hal_stop_all(STOP_COAST);   /* release the HOLD force */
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