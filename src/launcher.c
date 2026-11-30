#include "launcher.h"
#include "gripper.h"
#include "actuator.h"
#include "hal.h"
#include "config.h"
#include "common.h"

static pthread_mutex_t launch_lock = PTHREAD_MUTEX_INITIALIZER;
static bool ready;

int launcher_init(void)
{
    if (!hal_motor_present(MOTOR_LAUNCHER)) { LOG("launcher", "motor not found"); return -1; }
    pthread_mutex_lock(&launch_lock);
    int rc = motor_run_until_stall(MOTOR_LAUNCHER, -LAUNCH_HOME_SPEED, 3000);
    if (rc == 0) {
        hal_motor_reset_pos(MOTOR_LAUNCHER, 0);
        hal_motor_stop(MOTOR_LAUNCHER, STOP_COAST);
        ready = true;
        LOG("launcher", "calibrated, home = 0");
    } else {
        LOG("launcher", "calibration failed");
    }
    pthread_mutex_unlock(&launch_lock);
    return rc;
}

int launcher_reload(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&launch_lock);
    int rc = hal_motor_run_to_abs(MOTOR_LAUNCHER, 0, LAUNCH_RETURN_SPEED, STOP_COAST);
    if (rc == 0) rc = motor_wait_done(MOTOR_LAUNCHER, 0, 2000);
    hal_motor_stop(MOTOR_LAUNCHER, STOP_COAST);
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
    /* 用 BRAKE 收尾：臂突然停下，球靠慣性飛出 */
    int rc = hal_motor_run_to_abs(MOTOR_LAUNCHER, LAUNCH_ANGLE_DEG, speed, STOP_BRAKE);
    if (rc == 0) rc = motor_wait_done(MOTOR_LAUNCHER, LAUNCH_ANGLE_DEG, 1000);
    hal_motor_stop(MOTOR_LAUNCHER, STOP_BRAKE);
    LOG("launcher", "fired at %d%% (%d count/s) in %llu ms", power_pct, speed,
        (unsigned long long)(now_ms() - t0));
    pthread_mutex_unlock(&launch_lock);

    sleep_ms(150);
    launcher_reload();
    return rc;
}

int launcher_shoot(int power_pct)
{
    if (gripper_open() != 0) LOG("launcher", "warning: gripper did not open");
    sleep_ms(200);   /* 等球落進杓子 */
    return launcher_fire(power_pct);
}
