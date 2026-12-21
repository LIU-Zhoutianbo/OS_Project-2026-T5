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
#include <stdlib.h>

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
    /* 2026-12-20 (Felix): after every swing the club must be back at the ready position. motor_wait_done also returns when the club is
     * blocked half-way (object, body), so check where it really is and push again, at most LAUNCH_RELOAD_TRIES times */
    int rc = 0, pos = 0;
    for (int i = 0; i < LAUNCH_RELOAD_TRIES; i++) {
        rc = hal_motor_run_to_abs(MOTOR_LAUNCHER, 0, LAUNCH_RETURN_SPEED, STOP_HOLD);
        if (rc == 0) rc = motor_wait_done(MOTOR_LAUNCHER, 0, 2000);
        hal_motor_get_pos(MOTOR_LAUNCHER, &pos);
        if (abs(pos) <= LAUNCH_READY_TOL_DEG) break;
        LOG("launcher", "return: club stopped at %d deg, not at the ready position (blocked?), try again", pos);
        sleep_ms(300);
    }
    hal_motor_stop(MOTOR_LAUNCHER, STOP_HOLD);       /* 2026-12-13: HOLD after pulling back, so the next swing starts from the same position */
    if (abs(pos) > LAUNCH_READY_TOL_DEG) { LOG("launcher", "return: club still at %d deg, re-checked before the next swing", pos); rc = -1; }
    else LOG("launcher", "club back at the ready position (%d deg)", pos);
    pthread_mutex_unlock(&launch_lock);
    return rc;
}

int launcher_fire(int power_pct)
{
    if (!ready) return -1;
    power_pct = clampi(power_pct, 10, 100);
    int speed = hal_motor_max_speed(MOTOR_LAUNCHER) * power_pct / 100;

    /* 2026-12-20: make sure the club starts from the ready position (the last return may have been blocked) */
    int p_now = 0;
    hal_motor_get_pos(MOTOR_LAUNCHER, &p_now);
    if (abs(p_now) > LAUNCH_READY_TOL_DEG) { LOG("launcher", "club at %d deg before the swing, bring it back first", p_now); launcher_reload(); }

    pthread_mutex_lock(&launch_lock);
    uint64_t t0 = now_ms();
    /* finish with BRAKE: after hitting the object the club stops at once, and doesn't keep turning into the robot body */
    int rc, pos = 0;
    if (LAUNCH_DIRECT) {
        /* 2026-12-19: full raw power (no speed regulation): the regulated run took 425 ms for 173° and hit too softly.
         * Brake already at LAUNCH_DIRECT_BRAKE_DEG, because the club overshoots more at this speed */
        /* 2026-12-19: wind up first (pull the club further back), so it has more angle to speed up before it reaches the object */
        if (LAUNCH_WINDUP_DEG > 0) {
            hal_motor_run_to_abs(MOTOR_LAUNCHER, -LAUNCH_WINDUP_DEG, LAUNCH_RETURN_SPEED, STOP_HOLD);
            motor_wait_done(MOTOR_LAUNCHER, -LAUNCH_WINDUP_DEG, 1500);
            sleep_ms(100);
            t0 = now_ms();
        }
        rc = hal_motor_run_direct(MOTOR_LAUNCHER, power_pct);
        bool boosted = false;
        int last_pos = -LAUNCH_WINDUP_DEG; uint64_t last_move = now_ms(), t_hit = 0;
        while (rc == 0) {
            if (hal_motor_get_pos(MOTOR_LAUNCHER, &pos) == 0) {
                if (!t_hit && pos >= LAUNCH_HIT_DEG) t_hit = now_ms();
                if (pos >= LAUNCH_DIRECT_BRAKE_DEG) break;
                if (pos > last_pos + 2) { last_pos = pos; last_move = now_ms(); }
            }
            /* blocked (object jammed, club stuck): don't keep pushing at full power, it strains the gears */
            if (now_ms() - last_move > (boosted ? LAUNCH_BOOST_MS : last_pos > LAUNCH_HIT_DEG + 20 ? LAUNCH_STUCK_PAST_MS : LAUNCH_STUCK_MS)) {
                /* 2026-12-21: stuck before the follow-through angle: one short push at full power, so the club really swings through to the front */
                if (LAUNCH_BOOST_MS > 0 && !boosted && pos < LAUNCH_FOLLOW_DEG) {
                    boosted = true;
                    last_move = now_ms();
                    LOG("launcher", "club slow at %d deg, full power to swing through", pos);
                    hal_motor_run_direct(MOTOR_LAUNCHER, 100);
                    continue;
                }
                LOG("launcher", "club blocked at %d deg, stop pushing", pos); rc = -1; break;
            }
            if (now_ms() - t0 > 1500) { rc = -1; break; }
            sleep_ms(2);
        }
        hal_motor_stop(MOTOR_LAUNCHER, STOP_BRAKE);
        if (t_hit) LOG("launcher", "swing: from -%d to the hit angle %d deg in %llu ms (avg %.0f deg/s)", LAUNCH_WINDUP_DEG, LAUNCH_HIT_DEG,
                       (unsigned long long)(t_hit - t0), (LAUNCH_HIT_DEG + LAUNCH_WINDUP_DEG) * 1000.0 / (double)(t_hit - t0 + 1));
        sleep_ms(100);
    } else {
        rc = hal_motor_run_to_abs(MOTOR_LAUNCHER, LAUNCH_ANGLE_DEG, speed, STOP_BRAKE);
        if (rc == 0) rc = motor_wait_done(MOTOR_LAUNCHER, LAUNCH_ANGLE_DEG, 1000);
        hal_motor_stop(MOTOR_LAUNCHER, STOP_BRAKE);
    }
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