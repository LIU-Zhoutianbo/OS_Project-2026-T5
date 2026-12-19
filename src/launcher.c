/*
 * launcher.c — side golf club (see launcher.h for the explanation)
 * Changed back on 2026-12-12 to the very first version (swing to a fixed angle → brake → pull back), plus:
 *   - LAUNCH_AUTO_CAL = 0: don't turn until stuck, trust that the club is already in the ready position at start-up
 *   - after the swing, check whether it reached LAUNCH_HIT_DEG (didn't reach it = blocked, the object was not hit)
 */
#include "launcher.h"
#include "actuator.h"
#include "hal.h"
#include "config.h"
#include "common.h"

/* There is only one club, so only one move at a time */
static pthread_mutex_t launch_lock = PTHREAD_MUTEX_INITIALIZER;
static bool ready;

int launcher_init(void)
{
    if (!hal_motor_present(MOTOR_LAUNCHER)) { LOG("launcher", "motor not found"); return -1; }
    pthread_mutex_lock(&launch_lock);
    int rc = 0;
    if (LAUNCH_AUTO_CAL) {
        /* turn slowly backwards until stuck (club resting on the stop block behind) = ready position */
        rc = motor_run_until_stall(MOTOR_LAUNCHER, -LAUNCH_HOME_SPEED, LAUNCH_CAL_TIMEOUT_MS);
        if (rc != 0) LOG("launcher", "calibration failed: no stall in %d ms (check the back stop and LAUNCHER_DIR)",
                         LAUNCH_CAL_TIMEOUT_MS);
    } else {
        LOG("launcher", "LAUNCH_AUTO_CAL = 0: club assumed at the ready position now");
    }
    if (rc == 0) {
        hal_motor_reset_pos(MOTOR_LAUNCHER, 0);
        hal_motor_stop(MOTOR_LAUNCHER, STOP_HOLD);   /* 2026-12-13: HOLD the ready position, so the club doesn't drop down by itself */
        ready = true;
        LOG("launcher", "ready: home = 0, hit at %d deg, brake at %d deg", LAUNCH_HIT_DEG, LAUNCH_ANGLE_DEG);
    }
    pthread_mutex_unlock(&launch_lock);
    return rc;
}

int launcher_reload(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&launch_lock);
    int rc = hal_motor_run_to_abs(MOTOR_LAUNCHER, 0, LAUNCH_RETURN_SPEED, STOP_HOLD);
    if (rc == 0) rc = motor_wait_done(MOTOR_LAUNCHER, 0, 2000);
    hal_motor_stop(MOTOR_LAUNCHER, STOP_HOLD);       /* 2026-12-13: HOLD after pulling back, so the next swing starts from the same position */
    pthread_mutex_unlock(&launch_lock);
    return rc;
}

int launcher_fire(int power_pct)
{
    if (!ready) return -1;
    power_pct = clampi(power_pct, 10, 100);
    int speed = hal_motor_max_speed(MOTOR_LAUNCHER) * power_pct / 100;

    pthread_mutex_lock(&launch_lock);
    uint64_t t0 = now_ms();
    /* finish with BRAKE: after hitting the object the club stops at once, and doesn't keep turning into the robot body */
    int rc = hal_motor_run_to_abs(MOTOR_LAUNCHER, LAUNCH_ANGLE_DEG, speed, STOP_BRAKE);
    if (rc == 0) rc = motor_wait_done(MOTOR_LAUNCHER, LAUNCH_ANGLE_DEG, 1000);
    hal_motor_stop(MOTOR_LAUNCHER, STOP_BRAKE);
    int pos = 0;
    hal_motor_get_pos(MOTOR_LAUNCHER, &pos);
    LOG("launcher", "fired at %d%% (%d count/s) in %llu ms, stopped at %d deg%s", power_pct, speed,
        (unsigned long long)(now_ms() - t0), pos, pos < LAUNCH_HIT_DEG ? " -- did NOT reach the hit angle (blocked?)" : "");
    pthread_mutex_unlock(&launch_lock);

    sleep_ms(150);
    launcher_reload();
    return pos < LAUNCH_HIT_DEG ? -1 : rc;
}

int launcher_shoot(int power_pct)
{
    /* The very first version opened the gripper first and waited for the ball to drop into the scoop; the golf club is on the side of the robot and the object is already in front of the club head, so just swing */
    return launcher_fire(power_pct);
}