/*
 * gripper.c — gripper (see gripper.h for the explanation)
 *
 * Rewritten 2026-12-12: this gripper never gets stuck at the end of its travel (the gears slip), so the old calibration "open until stuck = fully open" waited forever;
 * forcing it fully closed also bends the mechanism. Now the angles are hard-coded in config.h (measured with fully closed = 0), grabbing only closes to GRIP_CLOSE_POS,
 * and at the start the claws must be at the rest position GRIP_CLOSE_POS. Whether something is held is now checked with the ultrasonic sensor.
 */
#include "gripper.h"
#include "actuator.h"
#include "hal.h"
#include "robot_state.h"
#include "config.h"
#include "common.h"

#include <stdlib.h>

/* The gripper may be called by the main program and (in the future) other threads at the same time; a mutex makes sure only one move runs at a time */
static pthread_mutex_t grip_lock = PTHREAD_MUTEX_INITIALIZER;
static bool ready;
static bool closed;
static volatile bool need_recal;    /* 2026-12-20: set when something may have knocked the claws / made the gears slip */

void gripper_request_recal(const char *why)
{
    if (!GRIP_RECAL || need_recal) return;
    need_recal = true;
    LOG("gripper", "claws may be knocked out of place (%s): re-zero at the next open", why);
}

/* Turn to target; stops early if blocked (something grabbed). Fully open to fully closed is many degrees, so the timeout is based on the distance. grip_lock must be held before calling */
static int move_to_speed(int target, int speed, stop_mode_t end)
{
    int now = 0;
    hal_motor_get_pos(MOTOR_GRIPPER, &now);
    unsigned timeout = (unsigned)(abs(target - now) * 1000 / speed) + 1000;
    int rc = hal_motor_run_to_abs(MOTOR_GRIPPER, target, speed, end);
    if (rc == 0) rc = motor_wait_done(MOTOR_GRIPPER, target, timeout);
    return rc;
}
static int move_to(int target, stop_mode_t end) { return move_to_speed(target, GRIP_SPEED, end); }

/* 2026-12-20 (Felix): the claws can be knocked (opponent, wall) or the gears can slip, then the motor angle no longer matches the claws
 * (and the two claws may no longer be symmetric), so "open" / "close" end at the wrong place. Not done routinely (wear, Felix sets the
 * claws by hand at the start): only at the next open after gripper_request_recal() was called. Re-zero: the gears slip at the fully-open mechanical stop instead of
 * blocking, so turning GRIP_RECAL_OVERRUN past the stop (slowly) always leaves the claws exactly AT the stop, whatever the error was.
 * Then that position is GRIP_STOP_POS again. grip_lock must be held. */
static void recalibrate_at_stop(void)
{
    int before = 0, after = 0;
    hal_motor_get_pos(MOTOR_GRIPPER, &before);
    if (before < GRIP_STOP_POS - 50) move_to(GRIP_STOP_POS - 50, STOP_HOLD);   /* normal speed up to just before the stop */
    move_to_speed(GRIP_STOP_POS + GRIP_RECAL_OVERRUN, GRIP_RECAL_SPEED, STOP_HOLD);   /* then slowly past it */
    hal_motor_get_pos(MOTOR_GRIPPER, &after);
    hal_motor_stop(MOTOR_GRIPPER, STOP_COAST);
    sleep_ms(50);
    hal_motor_reset_pos(MOTOR_GRIPPER, GRIP_STOP_POS);
    LOG("gripper", "recalibrated at the open stop: motor %d -> %d, now = %d (stop)", before, after, GRIP_STOP_POS);
}

int gripper_init(void)
{
    if (!hal_motor_present(MOTOR_GRIPPER)) { LOG("gripper", "motor not found"); return -1; }
    if (GRIP_RANGE_DEG == 0) {
        LOG("gripper", "GRIP_OPEN_POS not set in config.h (measure it with ./grip_jog.sh) -> gripper disabled");
        return -1;
    }
    pthread_mutex_lock(&grip_lock);
    /* 2026-12-19: the start area is a square and the robot only fits with the front claws OPEN, so by default they start open (GRIP_START_OPEN) */
    hal_motor_reset_pos(MOTOR_GRIPPER, GRIP_START_OPEN ? GRIP_START_POS : GRIP_CLOSE_POS);
    ready = true;
    closed = !GRIP_START_OPEN;
    LOG("gripper", "claws assumed %s now (= %d); open = %d, closed = %d", GRIP_START_OPEN ? "OPEN" : "closed",
        GRIP_START_OPEN ? GRIP_START_POS : GRIP_CLOSE_POS, GRIP_OPEN_POS, GRIP_CLOSE_POS);
    pthread_mutex_unlock(&grip_lock);
    return 0;
}

int gripper_open(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&grip_lock);
    /* First stop exactly on the target with HOLD, then let go. If it stops with COAST directly, at 900°/s it overshoots by more than 200 degrees,
     * the gears slip at the end of the mechanism → the motor angle and the real claw position no longer match */
    /* 2026-12-13: on the real robot the claws did not open when "putting down" at the centre circle, and the robot reversed dragging the object.
     * After opening, check that the motor really reached near fully open; if not (stopped halfway), push again at most 2 times, and write every step to the log to make it easy to check */
    int p0 = 0, p = 0;
    hal_motor_get_pos(MOTOR_GRIPPER, &p0);
    uint64_t t0 = now_ms();
    if (GRIP_RECAL && need_recal) { recalibrate_at_stop(); need_recal = false; }
    int rc = move_to(GRIP_OPEN_POS, STOP_HOLD);
    hal_motor_get_pos(MOTOR_GRIPPER, &p);
    for (int i = 0; i < 2 && abs(p - GRIP_OPEN_POS) > 30; i++) {
        LOG("gripper", "open: stopped at %d (target %d), push again", p, GRIP_OPEN_POS);
        need_recal = GRIP_RECAL;   /* the claws were held back by something: re-zero at the next open */
        rc = move_to(GRIP_OPEN_POS, STOP_HOLD);
        hal_motor_get_pos(MOTOR_GRIPPER, &p);
    }
    hal_motor_stop(MOTOR_GRIPPER, STOP_COAST);
    LOG("gripper", "open: %d -> %d in %llu ms%s", p0, p, (unsigned long long)(now_ms() - t0),
        abs(p - GRIP_OPEN_POS) > 30 ? " -- did NOT reach fully open" : "");
    rc = abs(p - GRIP_OPEN_POS) > 30 ? -1 : 0;
    if (rc == 0) closed = false;
    pthread_mutex_unlock(&grip_lock);
    return rc;
}

/* 2026-12-21 (Felix: save time): move the EMPTY claws without waiting: the motor turns while the robot drives. The claws hold nothing,
 * so 'closed' stays false (it means "holding an object"). gripper_wait_empty waits for the end of the move */
static int empty_target = GRIP_OPEN_POS;
int gripper_move_empty(bool open)
{
    if (!ready) return -1;
    if (open && GRIP_RECAL && need_recal) return gripper_open();   /* re-zero needs the slow blocking open */
    pthread_mutex_lock(&grip_lock);
    empty_target = open ? GRIP_OPEN_POS : GRIP_CLOSE_POS;
    int rc = hal_motor_run_to_abs(MOTOR_GRIPPER, empty_target, GRIP_SPEED, STOP_HOLD);
    pthread_mutex_unlock(&grip_lock);
    return rc;
}

int gripper_wait_empty(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&grip_lock);
    int p = 0;
    uint64_t t0 = now_ms();
    motor_wait_done(MOTOR_GRIPPER, empty_target, 5000);
    hal_motor_get_pos(MOTOR_GRIPPER, &p);
    LOG("gripper", "empty claws at %d (target %d), waited %llu ms", p, empty_target, (unsigned long long)(now_ms() - t0));
    pthread_mutex_unlock(&grip_lock);
    return abs(p - empty_target) > 30 ? -1 : 0;
}

/* 2026-12-22 (Felix: save time): put an object down. Open only GRIP_RELEASE_FRAC of the way (enough to let go), then go on opening without
 * waiting while the robot backs off: about 1.5 s less than a full open */
int gripper_release(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&grip_lock);
    const int rel = GRIP_CLOSE_POS + (int)((GRIP_OPEN_POS - GRIP_CLOSE_POS) * GRIP_RELEASE_FRAC);
    int p0 = 0, p = 0;
    hal_motor_get_pos(MOTOR_GRIPPER, &p0);
    uint64_t t0 = now_ms();
    int rc = move_to(rel, STOP_HOLD);
    hal_motor_get_pos(MOTOR_GRIPPER, &p);
    closed = false;
    empty_target = GRIP_OPEN_POS;
    hal_motor_run_to_abs(MOTOR_GRIPPER, GRIP_OPEN_POS, GRIP_SPEED, STOP_HOLD);
    LOG("gripper", "release: %d -> %d in %llu ms, opening on while driving", p0, p, (unsigned long long)(now_ms() - t0));
    pthread_mutex_unlock(&grip_lock);
    return rc == 0 && abs(p - rel) <= 60 ? 0 : -1;
}

int gripper_close(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&grip_lock);
    int rc = move_to(GRIP_CLOSE_POS, STOP_HOLD);   /* reached the end or blocked by the ball */
    hal_motor_stop(MOTOR_GRIPPER, STOP_HOLD);       /* keep the grip force */
    if (rc == 0) closed = true;
    pthread_mutex_unlock(&grip_lock);
    return rc;
}

/* Look at the next GRIP_US_SAMPLES new ultrasonic readings; if GRIP_US_HITS or more "look like an object" = the object is between the two claws.
 * When the object is pressed against the ultrasonic sensor the reading is not 0 (measured 2026-12-12):
 *   mostly 40–86 mm; but when a flat solid face is pressed fully against it, it always reads a false distance of 326 (same for a standing cylinder and the cube's solid face).
 *   Empty claws read 2550 (no echo) or the distance to the wall / object in front.
 * So one reading counts as "looks like an object": ≤ GRIP_US_HAS_MM, or inside the false-reading range GRIP_US_FLAT_LO_MM–GRIP_US_FLAT_HI_MM.
 * (Can't use "closer than the wall": it would be wrong when another object happens to be 30–40 cm in front) */
/* 2026-12-19: cheap flag (no waiting): the claws are closed on something, or at the rest position. move_turn() uses it to turn slower */
bool gripper_is_closed(void) { return closed; }

bool gripper_has_ball(void)
{
    sensor_snapshot_t s;
    state_get_sensors(&s);
    uint32_t last = s.us_seq;
    int got = 0, hits = 0;
    uint64_t t0 = now_ms();
    while (got < GRIP_US_SAMPLES && now_ms() - t0 < 1000 && system_running()) {
        sleep_ms(10);
        state_get_sensors(&s);
        if (s.us_seq == last) continue;          /* no new ultrasonic reading yet */
        last = s.us_seq;
        got++;
        int d = s.us_raw_mm;
        if (d >= 0 && (d <= GRIP_US_HAS_MM || (d >= GRIP_US_FLAT_LO_MM && d <= GRIP_US_FLAT_HI_MM))) hits++;
    }
    LOG("gripper", "ultrasonic check: %d/%d readings look like an object (last raw %d)", hits, got, s.us_raw_mm);
    return hits >= GRIP_US_HITS;
}

int gripper_grab(void)
{
    if (gripper_close() != 0) return -1;
    if (!GRIP_US_CHECK) { LOG("gripper", "closed (GRIP_US_CHECK = 0: no ultrasonic check, assume grabbed)"); return 0; }
    if (gripper_has_ball()) { LOG("gripper", "ball grabbed"); return 0; }
    LOG("gripper", "missed, reopening");
    gripper_open();
    return -1;
}

static int cmp_int(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }

int gripper_us_median(void)
{
    sensor_snapshot_t s;
    state_get_sensors(&s);
    uint32_t last = s.us_seq;
    int v[5], n = 0;
    uint64_t t0 = now_ms();
    while (n < 5 && now_ms() - t0 < 1000 && system_running()) {
        sleep_ms(10);
        state_get_sensors(&s);
        if (s.us_seq == last) continue;
        last = s.us_seq;
        if (s.us_raw_mm >= 0) v[n++] = s.us_raw_mm;
    }
    if (n == 0) return -1;
    /* 2026-12-19 diagnosis: front reads 67 mm where the sensors command reads 670 mm in the same pose → log every raw sample */
    LOG("gripper", "us samples: %d %d %d %d %d (n=%d)", v[0], n > 1 ? v[1] : -1, n > 2 ? v[2] : -1, n > 3 ? v[3] : -1, n > 4 ? v[4] : -1, n);
    qsort(v, (size_t)n, sizeof v[0], cmp_int);
    return v[n / 2];
}

#define PARK_POS (GRIP_START_OPEN ? GRIP_START_POS : GRIP_CLOSE_POS)   /* where the claws must be at the next start-up */
void gripper_park(void)
{
    if (!ready) return;
    if (game_is_over()) {   /* after time is up the HAL refuses every run command */
        LOG("gripper", "time is up, motors locked: put the claws back to rest with ./grip_jog.sh before the next run");
        return;
    }
    pthread_mutex_lock(&grip_lock);
    int last = 0, now = 0;
    hal_motor_get_pos(MOTOR_GRIPPER, &last);
    now = last;
    hal_motor_run_to_abs(MOTOR_GRIPPER, PARK_POS, GRIP_SPEED, STOP_HOLD);   /* HOLD: stops exactly, doesn't overshoot */
    /* Don't use motor_wait_done: after Ctrl+C, system_running() is already false, so it would return at once */
    unsigned timeout = (unsigned)(abs(last - PARK_POS) * 1000 / GRIP_SPEED) + 1000;
    uint64_t t0 = now_ms(), moved = t0;
    while (now_ms() - t0 < timeout) {
        sleep_ms(20);
        hal_motor_get_pos(MOTOR_GRIPPER, &now);
        if (abs(now - PARK_POS) <= 3) break;
        if (abs(now - last) > 2) { last = now; moved = now_ms(); }
        else if (now_ms() - moved > 200) break;   /* blocked: still something in the claws? */
    }
    hal_motor_stop(MOTOR_GRIPPER, STOP_COAST);
    LOG("gripper", "parked at %d (rest = %d)%s", now, PARK_POS,
        abs(now - PARK_POS) > 20 ? " -- not at rest: fix it with ./grip_jog.sh before the next run" : "");
    pthread_mutex_unlock(&grip_lock);
}