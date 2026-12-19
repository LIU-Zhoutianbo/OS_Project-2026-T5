#include "movement.h"
#include "position.h"
#include "safety.h"
#include "robot_state.h"
#include "config.h"
#include "common.h"

#include <stdatomic.h>
#include <stdlib.h>

static pthread_mutex_t drive_lock = PTHREAD_MUTEX_INITIALIZER;
static atomic_int override_depth = 0;   /* >0 表示 safety / timer 接管中（可巢狀） */

const char *move_result_str(move_result_t r)
{
    static const char *n[] = { "OK", "ABORT_SAFETY", "ABORT_GAMEOVER", "STALLED", "TIMEOUT", "ERROR" };
    return (unsigned)r < sizeof n / sizeof n[0] ? n[r] : "?";
}

/* ---------------- 馬達仲裁 ---------------- */

bool drive_override_active(void) { return atomic_load(&override_depth) > 0; }

int drive_set(int left, int right)
{
    if (drive_override_active() || game_is_over()) return -1;    /* 快速路徑，不拿鎖 */
    pthread_mutex_lock(&drive_lock);
    int rc = -1;
    if (!drive_override_active() && !game_is_over()) {            /* 拿鎖後再確認一次 */
        rc  = hal_motor_run_forever(MOTOR_LEFT, left);
        rc |= hal_motor_run_forever(MOTOR_RIGHT, right);
    }
    pthread_mutex_unlock(&drive_lock);
    return rc;
}

void drive_stop(stop_mode_t mode)
{
    pthread_mutex_lock(&drive_lock);
    if (!drive_override_active()) {      /* 接管中由 safety 決定馬達狀態 */
        hal_motor_stop(MOTOR_LEFT, mode);
        hal_motor_stop(MOTOR_RIGHT, mode);
    }
    pthread_mutex_unlock(&drive_lock);
}

void drive_override_begin(void)
{
    atomic_fetch_add(&override_depth, 1);   /* 先設旗標，再拿鎖停車 → 之後的 drive_set 必定失敗 */
    pthread_mutex_lock(&drive_lock);
    hal_motor_stop(MOTOR_LEFT, STOP_BRAKE);
    hal_motor_stop(MOTOR_RIGHT, STOP_BRAKE);
    pthread_mutex_unlock(&drive_lock);
}

void drive_override_force(int left, int right)
{
    pthread_mutex_lock(&drive_lock);
    hal_motor_run_forever(MOTOR_LEFT, left);     /* game over 時 HAL 自己會拒絕 */
    hal_motor_run_forever(MOTOR_RIGHT, right);
    pthread_mutex_unlock(&drive_lock);
}

void drive_override_end(void)
{
    pthread_mutex_lock(&drive_lock);
    hal_motor_stop(MOTOR_LEFT, STOP_BRAKE);
    hal_motor_stop(MOTOR_RIGHT, STOP_BRAKE);
    pthread_mutex_unlock(&drive_lock);
    atomic_fetch_sub(&override_depth, 1);
}

static move_result_t check_abort(void)
{
    if (game_is_over() || !system_running()) return MOVE_ABORT_GAMEOVER;
    if (drive_override_active()) return MOVE_ABORT_SAFETY;
    return MOVE_OK;
}

static move_result_t finish(move_result_t r)
{
    drive_stop(STOP_BRAKE);
    return r;
}

/* ---------------- 直走 ---------------- */

move_result_t move_straight(double mm, int max_speed)
{
    if (fabs(mm) < STRAIGHT_TOL_MM) return MOVE_OK;
    const int dir = mm > 0 ? 1 : -1;
    const double target = fabs(mm);
    const double vmax = clampi(abs(max_speed), DRIVE_MIN_SPEED, DRIVE_MAX_SPEED);

    sensor_snapshot_t s;
    state_get_sensors(&s);
    const int l0 = s.tacho_l, r0 = s.tacho_r;
    const double h0 = position_heading_cont();       /* 鎖住出發時的航向 */

    const uint64_t t0 = now_ms();
    const uint64_t timeout = (uint64_t)(target / (DRIVE_MIN_SPEED * MM_PER_COUNT) * 1000.0) + 2000;
    uint64_t progress_t = t0;
    double progress_mm = 0, prev_err = 0;
    struct timespec next;
    periodic_init(&next);

    for (;;) {
        move_result_t a = check_abort();
        if (a != MOVE_OK) return finish(a);

        state_get_sensors(&s);
        uint64_t now = now_ms();
        double done = dir * ((s.tacho_l - l0) + (s.tacho_r - r0)) * 0.5 * MM_PER_COUNT;
        double remain = target - done;
        if (remain <= STRAIGHT_TOL_MM) break;

        /* 速度曲線：時間線性加速、依剩餘距離 sqrt 減速 (v^2 = v0^2 + 2ad)，再乘上 safety 的限速 */
        double v_acc = DRIVE_MIN_SPEED + DRIVE_ACCEL * (now - t0) / 1000.0;
        double v_dec = sqrt(DRIVE_MIN_SPEED * DRIVE_MIN_SPEED + 2.0 * DRIVE_DECEL * remain / MM_PER_COUNT);
        double v = fmin(vmax * safety_speed_scale(dir), fmin(v_acc, v_dec));
        v = fmax(v, DRIVE_MIN_SPEED);

        /* 航向 PD：err > 0 表示偏右了，要往左修（右輪加速） */
        double err = h0 - position_heading_cont();
        double corr = HEADING_KP * err + HEADING_KD * (err - prev_err);
        prev_err = err;
        corr = clampd(corr, -0.5 * v, 0.5 * v);

        if (drive_set((int)(dir * v - corr), (int)(dir * v + corr)) != 0) {
            a = check_abort();
            return finish(a != MOVE_OK ? a : MOVE_ERROR);
        }

        if (done - progress_mm > 3.0) { progress_mm = done; progress_t = now; }
        else if (now - progress_t > STALL_TIMEOUT_MS) return finish(MOVE_STALLED);
        if (now - t0 > timeout) return finish(MOVE_TIMEOUT);

        periodic_wait(&next, CONTROL_PERIOD_MS);
    }
    return finish(MOVE_OK);
}

/* ---------------- 原地轉 ---------------- */

move_result_t move_turn(double deg, int max_speed)
{
    const double vmax = clampi(abs(max_speed), TURN_MIN_SPEED, TURN_MAX_SPEED);
    const double target = position_heading_cont() + deg;   /* 連續角度：可以轉超過 180° */
    const uint64_t t0 = now_ms();
    const uint64_t timeout = 1500 + (uint64_t)(fabs(deg) * 30);
    int settled = 0;
    double best_err = 1e9;
    uint64_t progress_t = t0;
    struct timespec next;
    periodic_init(&next);

    for (;;) {
        move_result_t a = check_abort();
        if (a != MOVE_OK) return finish(a);

        double err = target - position_heading_cont();
        uint64_t now = now_ms();
        /* 卡住偵測：一段時間誤差沒有變小（例如車尾頂著牆轉不動） */
        if (fabs(err) < best_err - 0.5) { best_err = fabs(err); progress_t = now; }
        else if (fabs(err) >= TURN_TOL_DEG && now - progress_t > STALL_TIMEOUT_MS * 2) return finish(MOVE_STALLED);
        if (fabs(err) < TURN_TOL_DEG) {
            /* 進入容許範圍：先煞車，等 3 個週期確認沒有滑過頭 */
            drive_stop(STOP_BRAKE);
            if (++settled >= 3) break;
        } else {
            settled = 0;
            double w = clampd(TURN_KP * fabs(err), TURN_MIN_SPEED, vmax);
            w = copysign(w, err);              /* err > 0 → 逆時針 → 右輪前進、左輪後退 */
            if (drive_set((int)-w, (int)w) != 0) {
                a = check_abort();
                return finish(a != MOVE_OK ? a : MOVE_ERROR);
            }
        }
        if (now_ms() - t0 > timeout) return finish(MOVE_TIMEOUT);
        periodic_wait(&next, CONTROL_PERIOD_MS);
    }
    return finish(MOVE_OK);
}

move_result_t move_turn_to(double abs_deg, int max_speed)
{
    pose_t p;
    position_get(&p);
    return move_turn(wrap_deg(abs_deg - p.theta), max_speed);
}

move_result_t move_goto(double x, double y, int speed, bool allow_reverse)
{
    pose_t p;
    position_get(&p);
    double dx = x - p.x, dy = y - p.y;
    double dist = hypot(dx, dy);
    if (dist < STRAIGHT_TOL_MM) return MOVE_OK;
    double heading = RAD2DEG(atan2(dy, dx));
    double turn = wrap_deg(heading - p.theta);
    if (allow_reverse && fabs(turn) > 90.0) {      /* 倒車過去比較近 */
        turn = wrap_deg(turn + 180.0);
        dist = -dist;
    }
    move_result_t r = move_turn(turn, TURN_MAX_SPEED);
    if (r != MOVE_OK) return r;
    return move_straight(dist, speed);
}

/* 等速前進/倒車直到卡住（撞牆）。卡住 = 成功 */
/* 2026-12-12：車尾裝觸碰感測器，倒車撞牆時「按下去」才算碰到牆。
 * 比看 tacho 停住可靠：輪子在地上打滑時 tacho 會一直跑，永遠等不到卡住。 */
move_result_t move_until_touch(int speed, unsigned timeout_ms, double max_mm)
{
    sensor_snapshot_t s;
    state_get_sensors(&s);
    const int l0 = s.tacho_l, r0 = s.tacho_r;
    const uint64_t t0 = now_ms();
    struct timespec next;
    periodic_init(&next);

    for (;;) {
        move_result_t a = check_abort();
        if (a != MOVE_OK) return finish(a);
        state_get_sensors(&s);
        if (s.touch_ok && s.touch) return finish(MOVE_OK);             /* 碰到牆了 */
        if (drive_set(speed, speed) != 0) return finish(MOVE_ERROR);
        double done = fabs(((s.tacho_l - l0) + (s.tacho_r - r0)) * 0.5 * MM_PER_COUNT);
        if (done > max_mm || now_ms() - t0 > timeout_ms) return finish(MOVE_TIMEOUT);
        periodic_wait(&next, CONTROL_PERIOD_MS);
    }
}

move_result_t move_until_stall(int speed, unsigned timeout_ms, double max_mm)
{
    sensor_snapshot_t s;
    state_get_sensors(&s);
    const int l0 = s.tacho_l, r0 = s.tacho_r;
    const uint64_t t0 = now_ms();
    uint64_t progress_t = t0;
    double progress_mm = 0;
    struct timespec next;
    periodic_init(&next);

    for (;;) {
        move_result_t a = check_abort();
        if (a != MOVE_OK) return finish(a);
        if (drive_set(speed, speed) != 0) return finish(MOVE_ERROR);

        state_get_sensors(&s);
        uint64_t now = now_ms();
        double done = fabs(((s.tacho_l - l0) + (s.tacho_r - r0)) * 0.5 * MM_PER_COUNT);
        if (done - progress_mm > 2.0) { progress_mm = done; progress_t = now; }
        else if (now - t0 > 300 && now - progress_t > 250) return finish(MOVE_OK);   /* 卡住了 */
        if (done > max_mm) return finish(MOVE_TIMEOUT);
        if (now - t0 > timeout_ms) return finish(MOVE_TIMEOUT);
        periodic_wait(&next, CONTROL_PERIOD_MS);
    }
}
