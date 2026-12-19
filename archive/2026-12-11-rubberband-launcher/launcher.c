/*
 * launcher.c — side golf club (see launcher.h for the explanation)
 *
 * Differences from the old catapult version:
 *   - the motor only turns in one direction and uses an "absolute angle" as the target (hold + 360·k), so errors don't add up
 *   - when ready the motor HOLDs, keeping the club pulled back: the lane is clear while driving, and it can strike as soon as the command comes
 *   - calibration: turn backwards until stuck. The back of the blocker pushes on the pin and presses the club forward against the stop block → it stops at the same angle every time
 */
#include "launcher.h"
#include "actuator.h"
#include "hal.h"
#include "config.h"
#include "common.h"
#include "robot_state.h"

#include <stdio.h>
#include <stdlib.h>

static pthread_mutex_t launch_lock = PTHREAD_MUTEX_INITIALIZER;
static bool ready;
static int  hold_pos;      /* current ready angle (absolute tacho, +360 after every strike) */

static int cycle_speed(void)
{
    return hal_motor_max_speed(MOTOR_LAUNCHER) * LAUNCH_CYCLE_SPEED_PCT / 100;
}

/* turn to target and HOLD. If it doesn't get there (jammed), release the motor and return -1. launch_lock must be held before calling */
static int go_to(int target)
{
    int speed = cycle_speed();
    int now;
    hal_motor_get_pos(MOTOR_LAUNCHER, &now);
    unsigned timeout = (unsigned)(abs(target - now) * 1000 / (speed > 0 ? speed : 1)) + 1500;
    int rc = hal_motor_run_to_abs(MOTOR_LAUNCHER, target, speed, STOP_HOLD);
    if (rc == 0) rc = motor_wait_done(MOTOR_LAUNCHER, target, timeout);
    hal_motor_get_pos(MOTOR_LAUNCHER, &now);
    if (abs(now - target) > LAUNCH_POS_TOL_DEG) {
        LOG("launcher", "stuck at %d (target %d): jammed? motor released", now, target);
        hal_motor_stop(MOTOR_LAUNCHER, STOP_COAST);
        return -1;
    }
    return rc;
}

/* set the "calibration point" to 0. launch_lock must be held before calling */
static int calibrate(void)
{
    int rc = 0;
#if LAUNCH_AUTO_CAL
    rc = motor_run_until_stall(MOTOR_LAUNCHER, -LAUNCH_HOME_SPEED, LAUNCH_CAL_TIMEOUT_MS);
    if (rc != 0)
        LOG("launcher", "calibration: no stall within %d ms (club stop missing? LAUNCHER_DIR wrong?) "
            "-> using the current position as 0", LAUNCH_CAL_TIMEOUT_MS);
#else
    LOG("launcher", "manual calibration: blocker must already rest against the back of the pin");
#endif
    hal_motor_reset_pos(MOTOR_LAUNCHER, 0);
    return rc;
}

int launcher_init(void)
{
    if (!hal_motor_present(MOTOR_LAUNCHER)) { LOG("launcher", "motor not found"); return -1; }
    pthread_mutex_lock(&launch_lock);
    int rc = calibrate();
    hold_pos = LAUNCH_RELEASE_DEG - LAUNCH_HOLD_MARGIN_DEG;
    int rc2 = go_to(hold_pos);                   /* pull the club back for the first time (it won't be released) */
    ready = rc2 == 0;
    LOG("launcher", "%s, hold = %d (release at %d)", ready ? "cocked" : "FAILED to cock",
        hold_pos, LAUNCH_RELEASE_DEG);
    pthread_mutex_unlock(&launch_lock);
    return ready ? rc : -1;
}

int launcher_reload(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&launch_lock);
    int rc = go_to(hold_pos);
    pthread_mutex_unlock(&launch_lock);
    return rc;
}

int launcher_fire(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&launch_lock);
    uint64_t t0 = now_ms();
    int target = hold_pos + 360;
    int rc = go_to(target);
    if (rc == 0) hold_pos = target;
    LOG("launcher", "fired %s, re-cocked in %llu ms (hold = %d)", rc == 0 ? "OK" : "but JAMMED",
        (unsigned long long)(now_ms() - t0), hold_pos);
    pthread_mutex_unlock(&launch_lock);
    return rc;
}

int launcher_shoot(void)
{
    return launcher_fire();
}

int launcher_measure_release(void)
{
    if (!hal_motor_present(MOTOR_LAUNCHER)) { LOG("launcher", "motor not found"); return -1; }
    pthread_mutex_lock(&launch_lock);
    calibrate();
    printf(">>> blocker turns slowly (%d deg/s). Press ENTER the moment the club snaps back. <<<\n",
           LAUNCH_MEASURE_SPEED);
    fflush(stdout);
    hal_motor_run_forever(MOTOR_LAUNCHER, LAUNCH_MEASURE_SPEED);
    getchar();
    int p;
    hal_motor_get_pos(MOTOR_LAUNCHER, &p);
    hal_motor_stop(MOTOR_LAUNCHER, STOP_BRAKE);
    /* reaction time for pressing ENTER is about 0.2 s → it turned LAUNCH_MEASURE_SPEED * 0.2 degrees too far */
    int est = p - LAUNCH_MEASURE_SPEED / 5;
    LOG("launcher", "ENTER at %d deg -> release is about %d deg (reaction time ~0.2 s subtracted)", p, est);
    printf("put this in config.h:  #define LAUNCH_RELEASE_DEG  %d\n", est);
    pthread_mutex_unlock(&launch_lock);
    return 0;
}