#include "movement.h"
#include "position.h"
#include "outline.h"
#include "safety.h"
#include "gripper.h"
#include "robot_state.h"
#include "config.h"
#include "common.h"

#include <stdatomic.h>
#include <stdlib.h>

static pthread_mutex_t drive_lock = PTHREAD_MUTEX_INITIALIZER;
static atomic_int override_depth = 0;   /* >0 表示 safety / timer 接管中（可巢狀） */
static atomic_bool front_guard = true;  /* 前進時用超音波防撞；靠近物體要夾取時關掉 */

void move_set_front_guard(bool on) { atomic_store(&front_guard, on); }

const char *move_result_str(move_result_t r)
{
    static const char *n[] = { "OK", "ABORT_SAFETY", "ABORT_GAMEOVER", "STALLED", "TIMEOUT", "BLOCKED", "ERROR" };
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

        /* rear bumper: only meaningful while reversing */
        if (dir < 0 && s.touch_ok && s.touch) {
            LOG("move", "rear bumper pressed, stop reversing");
            return finish(MOVE_STALLED);
        }
        /* front guard: ultrasonic is the only front protection now */
        if (dir > 0 && atomic_load(&front_guard) && s.us_mm > 0 && s.us_mm < FRONT_STOP_MM) {
            LOG("move", "front obstacle at %.0f mm, stop", s.us_mm);
            return finish(MOVE_STALLED);
        }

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

/* ---------------- fence-aware turning ----------------
 * The robot is T-shaped (striker wing on the left), so turning in place close to a fence can swing a
 * corner through it. Check the swept outline and, if the short way is blocked while the long way round
 * is free, take the long way. */
#define TURN_FENCE_MARGIN_MM 5.0

/* outline vertices (fore, left); while an object is held the closed claw tip is one more vertex */
static int outline_n(void) { return ROBOT_OUTLINE_N + (gripper_has_ball() ? 1 : 0); }
static void outline_pt(int i, double *f, double *l)
{
    if (i < ROBOT_OUTLINE_N) { *f = ROBOT_OUTLINE[i][0]; *l = ROBOT_OUTLINE[i][1]; }
    else { *f = ROBOT_FRONT_MM; *l = 0; }
}

static bool turn_is_clear(const pose_t *p, double deg)
{
    const int n = outline_n();
    const int steps = (int)(fabs(deg) / 3.0) + 1;
    for (int s = 1; s <= steps; s++) {
        double th = DEG2RAD(p->theta + deg * s / steps), c = cos(th), sn = sin(th);
        for (int i = 0; i < n; i++) {
            double f, l;
            outline_pt(i, &f, &l);
            double wx = p->x + f * c - l * sn;
            double wy = p->y + f * sn + l * c;
            if (wx < TURN_FENCE_MARGIN_MM || wx > FIELD_WIDTH_MM - TURN_FENCE_MARGIN_MM ||
                wy < TURN_FENCE_MARGIN_MM || wy > FIELD_LENGTH_MM - TURN_FENCE_MARGIN_MM) return false;
        }
    }
    return true;
}

static double fence_safe_turn(double deg)
{
    if (fabs(deg) < 1.0) return deg;
    pose_t p;
    position_get(&p);
    if (turn_is_clear(&p, deg)) return deg;
    double other = deg > 0 ? deg - 360.0 : deg + 360.0;
    if (turn_is_clear(&p, other)) {
        LOG("move", "turn %.0f deg would swing a corner into a fence, turning %.0f deg the other way", deg, other);
        return other;
    }
    LOG("move", "WARNING: turn %.0f deg may touch a fence (the other way too)", deg);
    return deg;
}

bool move_turn_clear(double deg)
{
    pose_t p;
    position_get(&p);
    return turn_is_clear(&p, deg);
}

/* ---------------- blocked / boundary awareness ---------------- */

/* Is any point of the outline within margin of a fence? */
static bool near_fence(const pose_t *p, double margin)
{
    double th = DEG2RAD(p->theta), c = cos(th), sn = sin(th);
    for (int i = 0; i < outline_n(); i++) {
        double f, l;
        outline_pt(i, &f, &l);
        double wx = p->x + f * c - l * sn;
        double wy = p->y + f * sn + l * c;
        if (wx < margin || wx > FIELD_WIDTH_MM - margin || wy < margin || wy > FIELD_LENGTH_MM - margin) return true;
    }
    return false;
}

move_result_t move_straight_escape(double mm, int max_speed)
{
    if (fabs(mm) < STRAIGHT_TOL_MM) return MOVE_OK;
    const int dir = mm > 0 ? 1 : -1;
    double remaining = fabs(mm);
    uint64_t blocked_since = 0;

    for (;;) {
        pose_t a, b;
        position_get(&a);
        move_result_t r = move_straight(dir * remaining, max_speed);
        if (r != MOVE_STALLED) return r;                 /* done, or aborted by safety / game over */

        position_get(&b);
        double th = DEG2RAD(a.theta);
        double moved = dir * ((b.x - a.x) * cos(th) + (b.y - a.y) * sin(th));
        if (moved > 0) remaining -= moved;
        if (remaining < STRAIGHT_TOL_MM) return MOVE_OK;

        uint64_t now = now_ms();
        if (moved > BLOCK_PROGRESS_MM) blocked_since = 0;   /* real progress: start counting again */
        if (blocked_since == 0) blocked_since = now;

        if (now - blocked_since >= BLOCK_ESCAPE_MS) {
            bool fence = near_fence(&b, 45.0);
            LOG("move", "blocked %s for %u s by %s at x=%.0f y=%.0f - backing off %.0f mm the other way",
                dir > 0 ? "forward" : "backward", BLOCK_ESCAPE_MS / 1000,
                fence ? "a fence (boundary)" : "an obstacle", b.x, b.y, ESCAPE_BACKOFF_MM);
            move_result_t e = move_straight(-dir * ESCAPE_BACKOFF_MM, max_speed);
            if (e == MOVE_ABORT_GAMEOVER || e == MOVE_ABORT_SAFETY) return e;
            return MOVE_BLOCKED;
        }
        sleep_ms(BLOCK_RETRY_PAUSE_MS);                  /* maybe it moves away (opponent); push again */
    }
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
    return move_turn(fence_safe_turn(wrap_deg(abs_deg - p.theta)), max_speed);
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
    move_result_t r = move_turn(fence_safe_turn(turn), TURN_MAX_SPEED);
    if (r != MOVE_OK) return r;
    return move_straight_escape(dist, speed);
}

/* 等速前進/倒車直到卡住（撞牆）。卡住 = 成功 */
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
        if (speed < 0 && s.touch_ok && s.touch) return finish(MOVE_OK);   /* rear bumper hit the wall */
        double done = fabs(((s.tacho_l - l0) + (s.tacho_r - r0)) * 0.5 * MM_PER_COUNT);
        if (done - progress_mm > 2.0) { progress_mm = done; progress_t = now; }
        else if (now - t0 > 300 && now - progress_t > 250) return finish(MOVE_OK);   /* 卡住了 */
        if (done > max_mm) return finish(MOVE_TIMEOUT);
        if (now - t0 > timeout_ms) return finish(MOVE_TIMEOUT);
        periodic_wait(&next, CONTROL_PERIOD_MS);
    }
}
