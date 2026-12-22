#include "movement.h"
#include "position.h"
#include "safety.h"
#include "robot_state.h"
#include "gripper.h"
#include "config.h"
#include "common.h"

#include <stdatomic.h>
#include <stdlib.h>

static pthread_mutex_t drive_lock = PTHREAD_MUTEX_INITIALIZER;
static bool        should_stand;            /* last command was a stop (guarded by drive_lock) */
static stop_mode_t stand_mode = STOP_BRAKE;
static uint64_t    stand_since;             /* or: since the last repeated stop */
static int         stand_l, stand_r;        /* wheel positions at that moment */
static bool        stand_ref;
static atomic_int override_depth = 0;   /* >0 表示 safety / timer 接管中（可巢狀） */

const char *move_result_str(move_result_t r)
{
    static const char *n[] = { "OK", "ABORT_SAFETY", "ABORT_GAMEOVER", "STALLED", "TIMEOUT", "ERROR", "BLOCKED" };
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
        should_stand = false;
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
        should_stand = true;
        stand_mode = mode;
        stand_since = now_ms();
        stand_ref = false;
    }
    pthread_mutex_unlock(&drive_lock);
}

/* 2026-12-21: called every 10 ms by the midline thread. The wheels should stand still, but one keeps turning (a stop command got lost)?
 * Then stop them again. Starts 150 ms after the stop (the robot rolls out first); 25 counts = 12 mm within 200 ms is far more than trembling. */
void drive_stand_watch(void)
{
    sensor_snapshot_t s;
    state_get_sensors(&s);
    pthread_mutex_lock(&drive_lock);
    const uint64_t now = now_ms();
    if (should_stand && stand_mode != STOP_COAST && !drive_override_active() && now - stand_since >= 150) {
        if (!stand_ref || now - stand_since >= 350) {
            if (!stand_ref) stand_since = now - 150;
            else stand_since += 200;
            stand_l = s.tacho_l; stand_r = s.tacho_r; stand_ref = true;
        } else if (abs(s.tacho_l - stand_l) > 25 || abs(s.tacho_r - stand_r) > 25) {
            LOG("move", "WHEELS TURN although stopped (left %+d, right %+d counts) -> stop again", s.tacho_l - stand_l, s.tacho_r - stand_r);
            hal_motor_stop(MOTOR_LEFT, stand_mode);
            hal_motor_stop(MOTOR_RIGHT, stand_mode);
            stand_since = now;
            stand_ref = false;
        }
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
    should_stand = false;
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
    return move_straight_watch(mm, max_speed, NULL, NULL);
}

/* 2026-12-19: move_straight with a watcher: called every control period with the distance driven so far and the latest sensors;
 * it may return a new (shorter or longer) total distance, or < 0 to keep the current one. The speed profile follows the new
 * target, so the robot slows down smoothly instead of stopping and starting again */
static int hold_cap = HOLD_MAX_SPEED;   /* 2026-12-22: a cube can not fall over: it is carried faster than a cylinder */
void move_set_hold_speed(int v) { hold_cap = v; }
int move_hold_speed(void) { return hold_cap; }

move_result_t move_straight_watch(double mm, int max_speed, straight_watch_fn watch, void *ctx)
{
    if (fabs(mm) < STRAIGHT_TOL_MM) return MOVE_OK;
    const int dir = mm > 0 ? 1 : -1;
    double target = fabs(mm);
    /* 2026-12-21: softer while an object is in the claws (a cylinder fell over) */
    const bool hold = gripper_is_closed();
    const double vmax = clampi(abs(max_speed), DRIVE_MIN_SPEED, hold ? hold_cap : DRIVE_MAX_SPEED);
    const double acc = hold ? (hold_cap > HOLD_MAX_SPEED ? HOLD_CUBE_ACCEL : HOLD_ACCEL) : DRIVE_ACCEL, dec = hold ? HOLD_DECEL : DRIVE_DECEL;

    sensor_snapshot_t s;
    state_get_sensors(&s);
    const int l0 = s.tacho_l, r0 = s.tacho_r;
    const double h0 = position_heading_cont();       /* 鎖住出發時的航向 */

    const uint64_t t0 = now_ms();
    const uint64_t timeout = (uint64_t)(target / (DRIVE_MIN_SPEED * MM_PER_COUNT) * 1000.0) + 2000;
    uint64_t progress_t = t0;
    /* 2026-12-19: the integral is remembered between straights (one value per direction): the motor difference is a property of
     * the robot, so the next straight starts with the right correction instead of swinging right first */
    static double integ_mem[2];
    const int di = dir > 0 ? 0 : 1;
    double integ = integ_mem[di];
    double progress_mm = 0, prev_err = 0, max_corr = 0;
    struct timespec next;
    periodic_init(&next);

    for (;;) {
        move_result_t a = check_abort();
        if (a != MOVE_OK) return finish(a);

        state_get_sensors(&s);
        uint64_t now = now_ms();
        double done = dir * ((s.tacho_l - l0) + (s.tacho_r - r0)) * 0.5 * MM_PER_COUNT;
        if (watch) {
            double nt = watch(done, &s, ctx);
            if (nt >= 0) target = nt;
        }
        double remain = target - done;
        if (remain <= STRAIGHT_TOL_MM) break;

        /* 速度曲線：時間線性加速、依剩餘距離 sqrt 減速 (v^2 = v0^2 + 2ad)，再乘上 safety 的限速 */
        double v_acc = DRIVE_MIN_SPEED + acc * (now - t0) / 1000.0;
        double v_dec = sqrt(DRIVE_MIN_SPEED * DRIVE_MIN_SPEED + 2.0 * dec * remain / MM_PER_COUNT);
        double v = fmin(vmax * safety_speed_scale(dir), fmin(v_acc, v_dec));
        v = fmax(v, DRIVE_MIN_SPEED);

        /* 航向 PD：err > 0 表示偏右了，要往左修（右輪加速） */
        double err = h0 - position_heading_cont();
        /* 2026-12-19: + integral term, removes the steady heading error a P-only loop leaves when one motor is stronger */
        integ = clampd(integ + err * CONTROL_PERIOD_MS / 1000.0, -HEADING_I_MAX / HEADING_KI, HEADING_I_MAX / HEADING_KI);
        /* the motor difference grows with speed, so the integral part is scaled by v / vmax: at the slow end of a straight it
         * no longer gives a large fixed speed difference (that turned the robot 2–4° left at the end of every side) */
        double corr = HEADING_KP * err + HEADING_KI * integ * (v / vmax) + (hold ? HOLD_HEADING_KD : HEADING_KD) * (err - prev_err);
        prev_err = err;
        corr = clampd(corr, -HEADING_CORR_FRAC * v, HEADING_CORR_FRAC * v);
        if (fabs(corr) > fabs(max_corr)) max_corr = corr;

        if (drive_set((int)(dir * v - corr), (int)(dir * v + corr)) != 0) {
            a = check_abort();
            return finish(a != MOVE_OK ? a : MOVE_ERROR);
        }

        if (done - progress_mm > 3.0) { progress_mm = done; progress_t = now; }
        else if (now - progress_t > STALL_TIMEOUT_MS) return finish(MOVE_STALLED);
        if (now - t0 > timeout) return finish(MOVE_TIMEOUT);

        periodic_wait(&next, CONTROL_PERIOD_MS);
    }
    integ_mem[di] = integ;
    /* 2026-12-19 diagnosis: wheel counts vs heading change. If the robot turned right although the right wheel turned MORE than the left,
     * something drags it (claw on the floor, object, cable); if the left wheel turned more, the control is at fault */
    state_get_sensors(&s);
    LOG("move", "straight %.0f mm: left %d, right %d counts, heading %+.1f deg, max corr %.0f, integ %.1f",
        mm, s.tacho_l - l0, s.tacho_r - r0, position_heading_cont() - h0, max_corr, integ);
    return finish(MOVE_OK);
}

/* ---------------- 原地轉 ---------------- */


/* 2026-12-19: blocked for a long time (fence, object, opponent) → "I hit a boundary", go back the other way */
static bool body_near_fence(const pose_t *p, double margin)
{
    const double c = cos(DEG2RAD(p->theta)), sn = sin(DEG2RAD(p->theta));
    const double f[4] = { ROBOT_FRONT_MM, ROBOT_FRONT_MM, -ROBOT_BACK_MM, -ROBOT_BACK_MM };
    const double l[4] = { ROBOT_HALF_WIDTH_MM, -ROBOT_HALF_WIDTH_MM, ROBOT_HALF_WIDTH_MM, -ROBOT_HALF_WIDTH_MM };
    for (int i = 0; i < 4; i++) {
        double wx = p->x + f[i] * c - l[i] * sn, wy = p->y + f[i] * sn + l[i] * c;
        if (wx < margin || wx > FIELD_WIDTH_MM - margin || wy < margin || wy > FIELD_LENGTH_MM - margin) return true;
    }
    return false;
}

/* 2026-12-20 (Felix): a complete escape when blocked (opponent robot, fence, an object we did not see).
 * How far the robot can drive from pose p in direction dir (+1 forward, -1 backward) before a corner of the body (claws included)
 * comes within 30 mm of a fence or the axle comes near the midline. Only fences and the midline are known; an opponent is not. */
/* the axle must stay behind this y, so the wheel edge stays out of the slow-down zone before the midline */
#define ESCAPE_AXLE_Y_MAX  (MIDLINE_Y_MM - MIDLINE_AXLE_WARN_MM - WHEEL_OUTER_HALF_MM)

static double free_run(const pose_t *p, int dir, double want)
{
    const double c = cos(DEG2RAD(p->theta)), sn = sin(DEG2RAD(p->theta));
    double run = 0;
    for (double d = 10.0; d <= want; d += 10.0) {
        pose_t q = *p;
        q.x += dir * d * c; q.y += dir * d * sn;
        /* 2026-12-21: near the midline, driving AWAY from it is always allowed (it was refused, so the robot could not back off after a strike) */
        if (body_near_fence(&q, 30.0) || (q.y > ESCAPE_AXLE_Y_MAX && q.y > p->y)) break;
        run = d;
    }
    return run;
}

/* how much space there is around an axle position: distance to the nearest fence or to the slow-down zone before the midline */
static double openness(double x, double y)
{
    double m = fmin(x, FIELD_WIDTH_MM - x);
    m = fmin(m, y);
    return fmin(m, ESCAPE_AXLE_Y_MAX - y);
}

move_result_t move_back_off(double mm, int speed)
{
    pose_t p;
    position_get(&p);
    double room = free_run(&p, -1, mm);
    if (room < 20.0) {
        LOG("move", "back off %.0f mm: no room behind (fence), stay", mm);
        return MOVE_OK;
    }
    if (room < mm) LOG("move", "back off: only %.0f of %.0f mm, a fence is behind", room, mm);
    return move_straight(-room, speed);
}

/* Blocked while driving in direction dir:
 *   1. back off the other way, only as far as there is room (never into a fence);
 *   2. if that is blocked too (pushed from both sides), say so and go on with step 3;
 *   3. side-step: turn ESCAPE_SIDESTEP_DEG to the side with more open space (away from the fences and the midline), drive up to
 *      ESCAPE_SIDESTEP_MM, so that the next try passes beside the obstacle instead of hitting it again.
 * The caller (move_goto) then turns toward its goal again and retries from there. */
static move_result_t escape_from_block(int dir, int speed)
{
    pose_t b;
    position_get(&b);
    const bool fence = body_near_fence(&b, 45.0);
    if (dir > 0) gripper_request_recal("blocked in front");
    double room = free_run(&b, -dir, ESCAPE_BACKOFF_MM);
    LOG("move", "ESCAPE: blocked %s by %s at (%.0f, %.0f) %.0f deg -> back off %.0f mm",
        dir > 0 ? "in front" : "behind", fence ? "a fence (or position error)" : "an obstacle (opponent / object)",
        b.x, b.y, b.theta, room);
    if (room >= 20.0) {
        move_result_t e = move_straight(-dir * room, speed);
        if (e == MOVE_ABORT_GAMEOVER || e == MOVE_ABORT_SAFETY) return e;
        if (e == MOVE_STALLED) LOG("move", "ESCAPE: backing off is blocked too (stuck between two things), try a side-step");
    }

    /* side-step: pick the side whose end point has more room; the robot drives forward (claws first, the ultrasonic looks ahead) */
    position_get(&b);
    int best = 0;
    double best_run = 0, best_score = -1e9;
    for (int side = 1; side >= -1; side -= 2) {
        pose_t q = b;
        q.theta = b.theta + side * ESCAPE_SIDESTEP_DEG;
        double run = free_run(&q, 1, ESCAPE_SIDESTEP_MM);
        double ex = q.x + run * cos(DEG2RAD(q.theta)), ey = q.y + run * sin(DEG2RAD(q.theta));
        double score = run + openness(ex, ey);
        if (run >= 60.0 && score > best_score) { best_score = score; best = side; best_run = run; }
    }
    if (best == 0) {
        LOG("move", "ESCAPE: no room for a side-step on either side, give up this goal");
        return MOVE_BLOCKED;
    }
    LOG("move", "ESCAPE: side-step %s %.0f deg, %.0f mm", best > 0 ? "left" : "right", ESCAPE_SIDESTEP_DEG, best_run);
    move_result_t e = move_turn(best * ESCAPE_SIDESTEP_DEG, TURN_MAX_SPEED);
    if (e == MOVE_STALLED) {                         /* can't turn that way (claws against something): try the other side */
        LOG("move", "ESCAPE: turn blocked, try the other side");
        e = move_turn(-2 * best * ESCAPE_SIDESTEP_DEG, TURN_MAX_SPEED);
    }
    if (e == MOVE_ABORT_GAMEOVER || e == MOVE_ABORT_SAFETY) return e;
    if (e == MOVE_OK) {
        e = move_straight(best_run, speed);
        if (e == MOVE_ABORT_GAMEOVER || e == MOVE_ABORT_SAFETY) return e;
    }
    return MOVE_BLOCKED;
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

        if (now - blocked_since >= BLOCK_ESCAPE_MS) return escape_from_block(dir, max_speed);
        LOG("move", "blocked, wait %d ms and push again (maybe the opponent moves away)", BLOCK_RETRY_PAUSE_MS);
        sleep_ms(BLOCK_RETRY_PAUSE_MS);
    }
}

static move_result_t move_turn_once(double deg, int max_speed);

/* 2026-12-22 (Felix): a turn that gets stuck (e.g. the object in the claws caught on the tape on the floor): turn back the other way a little,
 * that frees it, then try the rest of the turn again */
move_result_t move_turn(double deg, int max_speed)
{
    const double target = position_heading_cont() + deg;
    move_result_t r = move_turn_once(deg, max_speed);
    for (int i = 0; i < UNSTUCK_TRIES && r == MOVE_STALLED; i++) {
        const double rest = target - position_heading_cont();
        if (fabs(rest) < TURN_TOL_DEG) return MOVE_OK;
        LOG("move", "turn stuck with %+.0f deg to go: turn back %.0f deg the other way, then again", rest, UNSTUCK_DEG);
        move_turn_once(-copysign(UNSTUCK_DEG, rest), max_speed);
        r = move_turn_once(target - position_heading_cont(), max_speed);
    }
    return r;
}

static move_result_t move_turn_once(double deg, int max_speed)
{
    /* 2026-12-19: slower turns while an object is in the claws (it can slip out); the claws are closed while carrying an object */
    const bool hold = gripper_is_closed();
    const int turn_cap = hold ? TURN_HOLD_MAX_SPEED : TURN_MAX_SPEED;
    const double vmax = clampi(abs(max_speed), TURN_MIN_SPEED, turn_cap);
    const double target = position_heading_cont() + deg;   /* 連續角度：可以轉超過 180° */
    const uint64_t t0 = now_ms();
    const uint64_t timeout = 1500 + (uint64_t)(fabs(deg) * 30);
    int settled = 0;
    double best_err = 1e9, last_err = 0;
    uint64_t progress_t = t0;
    struct timespec next;
    periodic_init(&next);

    for (;;) {
        move_result_t a = check_abort();
        if (a != MOVE_OK) return finish(a);

        double err = target - position_heading_cont();
        uint64_t now = now_ms();
        /* 卡住偵測：一段時間誤差沒有變小（例如車尾頂著牆轉不動） */
        /* 2026-12-21: turned past the target: start counting again, otherwise the way back never beats best_err and counts as "stuck" */
        if (err * last_err < 0) { best_err = fabs(err); progress_t = now; }
        last_err = err;
        if (fabs(err) < best_err - 0.5) { best_err = fabs(err); progress_t = now; }
        else if (fabs(err) >= TURN_TOL_DEG && now - progress_t > STALL_TIMEOUT_MS * 2) return finish(MOVE_STALLED);
        if (fabs(err) < TURN_TOL_DEG) {
            /* 進入容許範圍：先煞車，等 3 個週期確認沒有滑過頭 */
            drive_stop(STOP_BRAKE);
            if (++settled >= 3) break;
        } else {
            settled = 0;
            double w = clampd(TURN_KP * fabs(err), TURN_MIN_SPEED, vmax);
            if (hold) w = fmin(w, TURN_MIN_SPEED + HOLD_TURN_ACCEL * (now - t0) / 1000.0);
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

/* 2026-12-21 (Felix: one smooth move instead of drive - stop - turn - stop): drive forward through n segments without stopping. Each segment is
 * len_mm long and turns the robot by turn_deg (0 = straight, > 0 = left). The heading that belongs to the distance driven so far is known at every
 * moment: feed-forward gives the two wheels the speeds for that curve, the heading error (gyro) corrects the rest.
 * Speed: 'fast', but from slow_from_mm on only 'slow' (the club pushes the object there). */
static move_result_t curve_impl(const curve_seg_t *seg, int n, int fast, double slow_from_mm, int slow, int sgn)
{
    double total = 0;
    for (int i = 0; i < n; i++) total += seg[i].len_mm;
    if (total < STRAIGHT_TOL_MM) return MOVE_OK;
    sensor_snapshot_t s;
    state_get_sensors(&s);
    const int l0 = s.tacho_l, r0 = s.tacho_r;
    const double h0 = position_heading_cont();
    const uint64_t t0 = now_ms();
    const uint64_t timeout = (uint64_t)(total / (DRIVE_MIN_SPEED * MM_PER_COUNT) * 1000.0) + 2000;
    uint64_t progress_t = t0;
    double progress_mm = 0, max_err = 0;
    struct timespec next;
    periodic_init(&next);
    for (;;) {
        move_result_t a = check_abort();
        if (a != MOVE_OK) return finish(a);
        state_get_sensors(&s);
        const uint64_t now = now_ms();
        const double done = sgn * ((s.tacho_l - l0) + (s.tacho_r - r0)) * 0.5 * MM_PER_COUNT;   /* reversing: sgn = -1 */
        const double remain = total - done;
        if (remain <= STRAIGHT_TOL_MM) break;

        /* which segment: the heading we should have now, and the curvature (rad per mm) */
        double href = h0, kappa = 0, at = 0;
        for (int i = 0; i < n; i++) {
            if (seg[i].len_mm <= 0) continue;
            if (done < at + seg[i].len_mm) {
                href += seg[i].turn_deg * fmax(done - at, 0.0) / seg[i].len_mm;
                kappa = DEG2RAD(seg[i].turn_deg) / seg[i].len_mm;
                break;
            }
            href += seg[i].turn_deg;
            at += seg[i].len_mm;
        }

        double v = fmin(fast, DRIVE_MIN_SPEED + DRIVE_ACCEL * (now - t0) / 1000.0);
        const double to_slow = fmax(slow_from_mm - done, 0.0);
        v = fmin(v, sqrt((double)slow * slow + 2.0 * DRIVE_DECEL * to_slow / MM_PER_COUNT));
        v = fmin(v, sqrt((double)DRIVE_MIN_SPEED * DRIVE_MIN_SPEED + 2.0 * DRIVE_DECEL * remain / MM_PER_COUNT));
        v = fmax(v * safety_speed_scale(sgn), DRIVE_MIN_SPEED);

        const double err = href - position_heading_cont();            /* > 0 = must turn more to the left */
        if (fabs(err) > fabs(max_err)) max_err = err;
        const double diff = v * kappa * AXLE_TRACK_MM / 2.0 + clampd(HEADING_KP * err, -0.5 * v, 0.5 * v);
        /* heading rate = (right - left) / track, the same formula forward and backward */
        if (drive_set((int)(sgn * v - diff), (int)(sgn * v + diff)) != 0) {
            a = check_abort();
            return finish(a != MOVE_OK ? a : MOVE_ERROR);
        }
        if (done - progress_mm > 3.0) { progress_mm = done; progress_t = now; }
        else if (now - progress_t > STALL_TIMEOUT_MS) return finish(MOVE_STALLED);
        if (now - t0 > timeout) return finish(MOVE_TIMEOUT);
        periodic_wait(&next, CONTROL_PERIOD_MS);
    }
    LOG("move", "curve %s%.0f mm: heading change %+.1f deg, biggest heading error %+.1f deg", sgn < 0 ? "BACK " : "", total, position_heading_cont() - h0, max_err);
    return finish(MOVE_OK);
}

move_result_t move_curve(const curve_seg_t *seg, int n, int fast, double slow_from_mm, int slow)
{
    return curve_impl(seg, n, fast, slow_from_mm, slow, 1);
}

/* 2026-12-22: the same curve driven backward (turn_deg = heading change while reversing): to come out of a corner the way we went in */
move_result_t move_curve_back(const curve_seg_t *seg, int n, int speed)
{
    return curve_impl(seg, n, speed, 0.0, speed, -1);
}

move_result_t move_turn_fine(double abs_deg)
{
    pose_t p;
    double err = 0;
    for (int i = 0; ; i++) {
        drive_stop(STOP_BRAKE);
        sleep_ms(TURN_FINE_WAIT_MS);
        position_get(&p);
        err = wrap_deg(abs_deg - p.theta);
        if (fabs(err) <= TURN_FINE_TOL_DEG || i >= TURN_FINE_TRIES) break;
        LOG("move", "fine turn: %+.1f deg to go", err);
        /* the gyro is about 0.1 s late, stopping by it overshot to the other side (+2.7, -2.4, +1.7 deg): turn by wheel counts instead */
        sensor_snapshot_t c;
        state_get_sensors(&c);
        const int l0 = c.tacho_l, r0 = c.tacho_r;
        const double counts = DEG2RAD(fabs(err)) * AXLE_TRACK_MM / 2.0 / MM_PER_COUNT;    /* per wheel, about 2 per degree */
        const int w = err > 0 ? TURN_FINE_SPEED : -TURN_FINE_SPEED;    /* > 0 = to the left */
        const uint64_t t0 = now_ms();
        struct timespec next;
        periodic_init(&next);
        while (now_ms() - t0 < 800) {
            state_get_sensors(&c);
            if ((abs(c.tacho_l - l0) + abs(c.tacho_r - r0)) / 2.0 >= counts - 0.5) break;
            move_result_t a = check_abort();
            if (a != MOVE_OK) return finish(a);
            if (drive_set(-w, w) != 0) { a = check_abort(); return finish(a != MOVE_OK ? a : MOVE_ERROR); }
            periodic_wait(&next, CONTROL_PERIOD_MS);
        }
    }
    LOG("move", "fine turn: heading error now %+.1f deg", err);
    return finish(MOVE_OK);
}

move_result_t move_turn_to(double abs_deg, int max_speed)
{
    pose_t p;
    position_get(&p);
    return move_turn(wrap_deg(abs_deg - p.theta), max_speed);
}

/* 2026-12-22 (Felix): drive and turn at the same time (an arc, then straight), do not stop and turn in place: saves time.
 * Plan: the arc of radius GOTO_ARC_R_MM on the side of the turn, leave it where the robot points at the target, then straight.
 * Only if the whole robot stays GOTO_ARC_CLEAR_MM inside the fences / round corners and away from the midline on the way; else the old way. */
static double body_gap(double x, double y, double th)
{
    static const double pts[][2] = { { ROBOT_FRONT_MM, ROBOT_HALF_WIDTH_MM }, { ROBOT_FRONT_MM, -ROBOT_HALF_WIDTH_MM },
                                     { -ROBOT_BACK_MM, ROBOT_HALF_WIDTH_MM }, { -ROBOT_BACK_MM, -ROBOT_HALF_WIDTH_MM } };
    const double c = cos(DEG2RAD(th)), s = sin(DEG2RAD(th));
    double g = 1e9;
    for (int i = 0; i < 4; i++) {
        const double px = x + pts[i][0] * c - pts[i][1] * s, py = y + pts[i][0] * s + pts[i][1] * c;
        g = fmin(g, fmin(fmin(px, FIELD_WIDTH_MM - px), fmin(py, MIDLINE_Y_MM - GOTO_ARC_MID_MM - py)));
        if (py < CORNER_R_MM && (px < CORNER_R_MM || px > FIELD_WIDTH_MM - CORNER_R_MM))
            g = fmin(g, CORNER_R_MM - hypot(px - (px < CORNER_R_MM ? CORNER_R_MM : FIELD_WIDTH_MM - CORNER_R_MM), py - CORNER_R_MM));
    }
    return g;
}

static bool goto_arc(const pose_t *p, double x, double y, int speed, move_result_t *res)
{
    const double R = GOTO_ARC_R_MM, th = DEG2RAD(p->theta);
    const double turn = wrap_deg(RAD2DEG(atan2(y - p->y, x - p->x)) - p->theta);
    if (!GOTO_ARC || fabs(turn) < GOTO_ARC_MIN_DEG) return false;
    const double side = turn > 0 ? 1.0 : -1.0;                       /* 1 = left (counter-clockwise) */
    const double cx = p->x - side * R * sin(th), cy = p->y + side * R * cos(th);
    const double d = hypot(x - cx, y - cy);
    if (d < R + 50.0) return false;                                   /* target too close: the arc can not point at it */
    const double phi = atan2(y - cy, x - cx), beta = phi - side * acos(R / d);   /* where the robot leaves the circle */
    double arc = RAD2DEG(beta + side * M_PI / 2.0) - p->theta;      /* heading change on the arc */
    arc = side > 0 ? fmod(fmod(arc, 360.0) + 360.0, 360.0) : -fmod(fmod(-arc, 360.0) + 360.0, 360.0);
    if (fabs(arc) > 200.0) return false;
    const double la = R * DEG2RAD(fabs(arc)), ls = sqrt(d * d - R * R);
    for (double t = 0; t <= la + ls; t += 10.0) {                     /* the whole way must be clear */
        double px, py, ph;
        if (t < la) {
            const double a = DEG2RAD(t / la * arc);
            ph = p->theta + t / la * arc;
            px = cx + side * R * sin(th + a);
            py = cy - side * R * cos(th + a);
        } else {
            ph = p->theta + arc;
            px = cx + R * cos(beta) + (t - la) * cos(DEG2RAD(ph));
            py = cy + R * sin(beta) + (t - la) * sin(DEG2RAD(ph));
        }
        if (body_gap(px, py, ph) < GOTO_ARC_CLEAR_MM) return false;
    }
    const curve_seg_t seg[2] = { { la, arc }, { ls, 0.0 } };
    const int v = gripper_is_closed() ? hold_cap : speed;
    LOG("move", "goto (%.0f, %.0f): arc %+.0f deg (%.0f mm), then %.0f mm straight, no stop", x, y, arc, la, ls);
    *res = move_curve(seg, 2, v, la + ls - 150.0, DRIVE_MIN_SPEED * 2);
    return true;
}

move_result_t move_goto(double x, double y, int speed, bool allow_reverse)
{
    /* 2026-12-20: retries. A blocked straight escapes (back off + side-step) and the robot tries again from where it ended up,
     * at most ESCAPE_ATTEMPTS times. A blocked turn (claws or tail against something): first back off a little and try again,
     * then turn the other way round. */
    int turn_fails = 0;
    for (int attempt = 0; ; attempt++) {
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
        if (attempt == 0 && turn_fails == 0 && dist > 0) {
            move_result_t ar;
            if (goto_arc(&p, x, y, speed, &ar)) {
                if (ar != MOVE_OK && ar != MOVE_STALLED) return ar;
                continue;                       /* small rest (or stalled): the old way from where it ended */
            }
        }
        if (turn_fails >= 2 && fabs(turn) > TURN_TOL_DEG) turn -= copysign(360.0, turn);   /* the other way round */
        move_result_t r = move_turn(turn, TURN_MAX_SPEED);
        if (r == MOVE_STALLED && turn_fails < 2) {
            turn_fails++;
            gripper_request_recal("turn blocked");
            if (turn_fails == 1) {
                LOG("move", "goto: turn blocked at (%.0f, %.0f), back off a little and try again", p.x, p.y);
                position_get(&p);
                if (free_run(&p, -1, 60.0) >= 40.0) move_back_off(80.0, DRIVE_MAX_SPEED / 2);
                else move_straight(60.0, DRIVE_MAX_SPEED / 2);       /* the tail is against a fence: go forward instead */
            } else {
                LOG("move", "goto: turn blocked again, turn the other way round");
            }
            continue;
        }
        if (r != MOVE_OK) return r;
        r = move_straight_escape(dist, speed);
        if (r != MOVE_BLOCKED || attempt >= ESCAPE_ATTEMPTS) return r;
        LOG("move", "goto (%.0f, %.0f): try again after the escape (%d/%d)", x, y, attempt + 1, ESCAPE_ATTEMPTS);
    }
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
        int v = speed;
        if (gripper_is_closed()) {      /* 2026-12-21: holding an object: start softly */
            int cap = (int)(DRIVE_MIN_SPEED + HOLD_ACCEL * (now_ms() - t0) / 1000.0);
            if (abs(v) > cap) v = v > 0 ? cap : -cap;
        }
        if (drive_set(v, v) != 0) return finish(MOVE_ERROR);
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
