#include "gripper.h"
#include "actuator.h"
#include "hal.h"
#include "robot_state.h"
#include "config.h"
#include "common.h"

/* 夾爪可能同時被主程式和（未來的）其他 thread 呼叫，用 mutex 讓一次只有一個動作 */
static pthread_mutex_t grip_lock = PTHREAD_MUTEX_INITIALIZER;
static bool ready;
static bool closed;

int gripper_init(void)
{
    if (!hal_motor_present(MOTOR_GRIPPER)) { LOG("gripper", "motor not found"); return -1; }
    pthread_mutex_lock(&grip_lock);
    int rc = motor_run_until_stall(MOTOR_GRIPPER, -GRIP_SPEED / 2, 3000);   /* 開到底 */
    if (rc == 0) {
        hal_motor_reset_pos(MOTOR_GRIPPER, 0);
        hal_motor_run_to_abs(MOTOR_GRIPPER, 5, GRIP_SPEED / 2, STOP_COAST); /* 離開機構極限一點點 */
        motor_wait_done(MOTOR_GRIPPER, 5, 500);
        ready = true;
        closed = false;
        LOG("gripper", "calibrated, open = 0, closed = %d", GRIP_CLOSE_DEG);
    } else {
        LOG("gripper", "calibration failed");
    }
    pthread_mutex_unlock(&grip_lock);
    return rc;
}

int gripper_open(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&grip_lock);
    int rc = hal_motor_run_to_abs(MOTOR_GRIPPER, 5, GRIP_SPEED, STOP_COAST);
    if (rc == 0) rc = motor_wait_done(MOTOR_GRIPPER, 5, 1500);
    hal_motor_stop(MOTOR_GRIPPER, STOP_COAST);
    if (rc == 0) closed = false;
    pthread_mutex_unlock(&grip_lock);
    return rc;
}

int gripper_close(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&grip_lock);
    int rc = hal_motor_run_to_abs(MOTOR_GRIPPER, GRIP_CLOSE_DEG, GRIP_SPEED, STOP_HOLD);
    if (rc == 0) rc = motor_wait_done(MOTOR_GRIPPER, GRIP_CLOSE_DEG, 1500);   /* 到底或被球擋住 */
    hal_motor_stop(MOTOR_GRIPPER, STOP_HOLD);                                  /* 維持夾力 */
    if (rc == 0) closed = true;
    pthread_mutex_unlock(&grip_lock);
    return rc;
}

/* The touch sensor is now the REAR bumper, so it says nothing about the gripper.
 * An object is held when the gripper stopped early (blocked by the object)
 * instead of reaching the fully closed angle. */
bool gripper_has_ball(void)
{
    int p = 0;
    if (hal_motor_get_pos(MOTOR_GRIPPER, &p) != 0) return false;
    return closed && p < GRIP_CLOSE_DEG - GRIP_BALL_MARGIN_DEG;
}

int gripper_grab(void)
{
    if (gripper_close() != 0) return -1;
    sleep_ms(50);   /* let the gripper position settle */
    if (gripper_has_ball()) { LOG("gripper", "ball grabbed"); return 0; }
    LOG("gripper", "missed, reopening");
    gripper_open();
    return -1;
}
