/*
 * main.c — starts all threads, provides the test commands and the main game flow
 *
 * Threads:
 *   main       : strategy / test commands (calls the blocking move_* / gripper_* / launcher_*)
 *   sensors    : reads the sensors at 100 Hz → shared snapshot (mutex + cond)
 *   position   : waits for a snapshot update → odometry + gyro fusion → pose (mutex)
 *   midline    : watches the middle line at 100 Hz, takes over the motors when needed
 *   gametimer  : 3 minutes up → stops all motors
 *   (sim)      : only in simulator mode, 1 kHz physics simulation
 */
#include "common.h"
#include "config.h"
#include "hal.h"
#include "robot_state.h"
#include "sensors.h"
#include "position.h"
#include "movement.h"
#include "gripper.h"
#include "launcher.h"
#include "safety.h"
#include "search.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static void on_signal(int sig) { (void)sig; system_request_shutdown(); }

static void print_pose(const char *label)
{
    pose_t p;
    position_get(&p);
    LOG("pose", "%-14s x=%7.1f  y=%7.1f  th=%7.1f", label, p.x, p.y, p.theta);
}

/* ------------------------------------------------------------------ */
/* Main game flow: the stage 3 strategy team changes things here        */

/* 2026-12-11: side golf club, one strike needs two stops (all parameters are in "Parking spots" in config.h)
 *   Parking spot 1 (drop spot): drive the axle to (PLACE_AXLE_X_MM, PLACE_AXLE_Y_MM), turn the front toward "object → aim point", open the gripper.
 *   Parking spot 2 (strike spot): put the object right in front of the club head, the front keeps the same direction (the cube face straightened by the gripper faces the club head):
 *       axle target T = O − (SWING_X + object radius + STRIKE_GAP)·u − SWING_Y·n
 *       O = object position, u = direction of the front, n = direction to the robot's left
 *     Route: reverse → turn right 90° → drive right → turn back left → drive forward (the club stays pulled back, the lane is clear) → strike.
 *   Every leg recalculates how far to drive from "the real position now", so a few mm off in one leg is made up in the next.
 *   go_to_spot = false: don't drive to parking spot 1, put it down right here (used by the test command strike). */
/* Claw position before looking for objects / measuring distance (2026-12-13): GRIP_LOOK_CLOSED = 1 → stay at the rest position (fully open claws block the ultrasonic sensor) */
static void claws_for_looking(void)
{
    if (GRIP_LOOK_CLOSED) gripper_close();
    else                  gripper_open();
}

/* Parking spot 1 (drop spot): drive the axle to (PLACE_AXLE_X_MM, PLACE_AXLE_Y_MM), front toward "object → aim point", open the gripper.
 * Returns the front direction when dropped *hd_out and the object position (*ox_out, *oy_out). go_to_spot = false: turn and drop right here.
 * 2026-12-12 split out of place_and_strike; the test command place also uses it. */
static move_result_t place_object(bool go_to_spot, double *hd_out, double *ox_out, double *oy_out)
{
    move_result_t r;
    pose_t p;
    double h;

    if (go_to_spot) {
        /* drive the axle to (PLACE_AXLE_X, PLACE_AXLE_Y) (changed to (250, 760) on 2026-12-12) */
        r = search_goto(FX(PLACE_AXLE_X_MM), PLACE_AXLE_Y_MM, true);   /* goes around other objects already seen */
        if (r == MOVE_STALLED) {
            /* common case: the object was grabbed next to a wall and the claws hit the wall when turning in place. Reverse away from the wall first and try again */
            LOG("main", "goto place spot: stalled, back off and retry");
            move_straight(-100.0, DRIVE_MAX_SPEED / 2);
            r = search_goto(FX(PLACE_AXLE_X_MM), PLACE_AXLE_Y_MM, true);
        }
        if (r != MOVE_OK) { LOG("main", "goto place spot: %s", move_result_str(r)); return r; }
    }
    /* the aim direction must be computed from "the object", not from the axle. The object position depends on the front direction → a few iterations converge */
    position_get(&p);
    h = atan2(AIM_Y_MM - p.y, FX(AIM_X_MM) - p.x);
    for (int i = 0; i < 4; i++) {
        double ox = p.x + GRAB_REACH_MM * cos(h), oy = p.y + GRAB_REACH_MM * sin(h);
        h = atan2(AIM_Y_MM - oy, FX(AIM_X_MM) - ox);
    }
    h -= DEG2RAD(LAUNCH_HEADING_OFFSET_DEG);
    /* the object flies toward "front + offset angle", so the front must turn to "target direction − offset angle" (already subtracted above). The offset is relative to the robot body, so no mirroring is needed when switching sides */
    r = move_turn_to(RAD2DEG(h), TURN_MAX_SPEED);
    if (r != MOVE_OK) return r;

    position_get(&p);                         /* use the real heading after turning: the object's direction follows it */
    double hd = p.theta;
    double ox = p.x + GRAB_REACH_MM * cos(DEG2RAD(hd)), oy = p.y + GRAB_REACH_MM * sin(DEG2RAD(hd));
    print_pose("place spot");
    gripper_open();
    LOG("main", "object placed at (%.0f, %.0f), heading %.1f", ox, oy, hd);
    *hd_out = hd; *ox_out = ox; *oy_out = oy;
    return MOVE_OK;
}

/* 打擊位的前後微調（只在 main.c，不用改 config.h）：正 = 車子再往前一點（物體離桿頭更近）。
 * 實測球桿打得到物體的前後範圍之後，把它調到範圍的正中間；測試時也能用環境變數 STRIKE_TRIM=-8 ./robot ... 暫時覆蓋 */
#define STRIKE_TRIM_MM  0.0
static double strike_trim(void)
{
    const char *e = getenv("STRIKE_TRIM");
    return e ? atof(e) : STRIKE_TRIM_MM;
}

static move_result_t place_and_strike(bool go_to_spot)
{
    move_result_t r;
    pose_t p;
    double hd, ox, oy;

    /* ---- Parking spot 1: drop spot ---- */
    r = place_object(go_to_spot, &hd, &ox, &oy);
    if (r != MOVE_OK) return r;
    double ux = cos(DEG2RAD(hd)), uy = sin(DEG2RAD(hd));
    double nx = -uy, ny = ux;                 /* robot's left */

    /* ---- Parking spot 2: strike spot ---- */
    double ahead = SWING_X_MM + OBJ_RADIUS_MM + STRIKE_GAP_MM - strike_trim();   /* how far in front of the axle the object centre must be */
    double txm = ox - ahead * ux - SWING_Y_MM * nx;
    double tym = oy - ahead * uy - SWING_Y_MM * ny;

    r = move_straight(-LAUNCH_BACKOFF_MM, DRIVE_MAX_SPEED / 2);   /* claws leave the object, so turning won't sweep it */
    if (r != MOVE_OK) return r;
    gripper_close();                          /* claws narrower: the object passes further from the claws on the left */

    r = move_turn_to(hd - 90.0, TURN_MAX_SPEED);                  /* turn right, front toward −n */
    if (r != MOVE_OK) return r;
    position_get(&p);
    r = move_straight((p.x - txm) * nx + (p.y - tym) * ny, DRIVE_MAX_SPEED / 2);   /* drive right onto the lane line */
    if (r != MOVE_OK) return r;

    r = move_turn_to(hd, TURN_MAX_SPEED);                         /* turn back to the direction used when dropping */
    if (r != MOVE_OK) return r;
    position_get(&p);
    r = move_straight((txm - p.x) * ux + (tym - p.y) * uy, STRIKE_SPEED);          /* the object slides into the lane and stops in front of the club head */
    if (r != MOVE_OK) return r;

    position_get(&p);
    double ef = (p.x - txm) * ux + (p.y - tym) * uy, el = (p.x - txm) * nx + (p.y - tym) * ny;
    print_pose("strike spot");
    LOG("main", "strike spot error: forward %+.0f mm, left %+.0f mm, heading %+.1f deg",
        ef, el, wrap_deg(p.theta - hd));
    launcher_shoot(LAUNCH_POWER_PCT);
    return MOVE_OK;
}

/* Start (2026-12-12): START_WALL_ALIGN = 1 → reverse into the side wall to correct x and heading;
 * 0 → trust the start position placed by hand (rear flat against the side wall), only drive forward until the rear won't sweep the wall when turning in place. */
static void start_from_wall(void)
{
    if (START_WALL_ALIGN) {
        wall_t side_wall = g_field_side == SIDE_LEFT ? WALL_WEST : WALL_EAST;
        if (position_align_wall(side_wall) != 0) LOG("main", "wall align failed, trust start pose");
    } else {
        double clear = sqrt(ROBOT_BACK_MM * ROBOT_BACK_MM + ROBOT_HALF_WIDTH_MM * ROBOT_HALF_WIDTH_MM)
                       - ROBOT_BACK_MM + 20.0;
        LOG("main", "START_WALL_ALIGN = 0: trust the start pose, drive %.0f mm away from the wall", clear);
        move_straight(clear, 200);
    }
    if (START_Y_US_CORRECT) {
        /* the rear against the side wall only fixes x; y (how far from our back line) is corrected by measuring the back wall with the ultrasonic sensor.
         * First drive forward until the claws won't sweep the side wall when turning in place, then measure with the front toward the back line (−90°). */
        pose_t p;
        position_get(&p);
        double to_side = g_field_side == SIDE_LEFT ? p.x : FIELD_WIDTH_MM - p.x;
        double need = sqrt(ROBOT_FRONT_MM * ROBOT_FRONT_MM + ROBOT_HALF_WIDTH_MM * ROBOT_HALF_WIDTH_MM) + 30.0 - to_side;
        if (need > 0) move_straight(need, 200);
        if (move_turn_to(-90.0, TURN_MAX_SPEED / 2) == MOVE_OK) {
            double applied = 0;
            int rc = position_us_correct(1.0, &applied);
            if (rc == 0) LOG("main", "start: y corrected by %+.0f mm using the back wall", applied);
            else         LOG("main", "start: y correction rejected (%d), keep the start y", rc);
        }
    }
    print_pose("after start");
}

/* Place in the centre circle (2026-12-12, parameters in the "Placing in the centre circle" section of config.h):
 *   1. drive to the staging point (CENTER_AXLE_X, CENTER_AXLE_Y − CENTER_STAGE_MM): here the whole robot is still far from the middle line, safety checks as usual
 *   2. front to 90°, drive straight forward until the axle = (CENTER_AXLE_X, CENTER_AXLE_Y)
 *   3. turn the front toward the centre of the circle → open the claws to drop it → reverse PLACE_BACKOFF_MM
 *   The claws may reach over the middle line (the rules allow it); safety only looks at the axle centre (stop line y = 920), so nothing special is needed here. */
static move_result_t place_center(void)
{
    double ax = FX(CENTER_AXLE_X_MM), ay = CENTER_AXLE_Y_MM;
    double cx = FX(CENTER_TARGET_X_MM), cy = CENTER_TARGET_Y_MM;
    move_result_t r = search_goto(ax, ay - CENTER_STAGE_MM, true);
    if (r != MOVE_OK) { LOG("main", "center: goto staging point: %s", move_result_str(r)); return r; }
    r = move_turn_to(90.0, TURN_MAX_SPEED);
    if (r != MOVE_OK) return r;

    pose_t p;
    position_get(&p);
    r = move_straight(ay - p.y, CENTER_APPROACH_SPEED);
    if (r == MOVE_OK) {
        position_get(&p);
        r = move_turn_to(RAD2DEG(atan2(cy - p.y, cx - p.x)), TURN_MAX_SPEED / 2);   /* front toward the circle centre */
    }
    if (r == MOVE_OK) {
        position_get(&p);
        double px = p.x + GRAB_REACH_MM * cos(DEG2RAD(p.theta)), py = p.y + GRAB_REACH_MM * sin(DEG2RAD(p.theta));
        print_pose("center spot");
        if (gripper_open() != 0) LOG("main", "center: WARNING gripper_open failed (claws may still hold the object)");
        sleep_ms(CENTER_RELEASE_WAIT_MS);   /* 2026-12-13: wait until the claws are really open and the object is settled, then reverse */
        LOG("main", "center: object placed at about (%.0f, %.0f), %.0f mm from the center", px, py, hypot(px - cx, py - cy));
    } else {
        LOG("main", "center: %s, object NOT placed", move_result_str(r));
    }
    move_result_t b = move_straight(-PLACE_BACKOFF_MM, DRIVE_MAX_SPEED / 2);
    print_pose("center done");
    return r != MOVE_OK ? r : b;
}

/* Grab + check (2026-12-12): when a wall is right in front of the claws, the ultrasonic reading is also very close and would be mistaken for a grab.
 * So after grabbing, reverse GRIP_VERIFY_BACK_MM and read again: a held object moves with the robot → reading unchanged; a wall doesn't move → reading grows.
 * Returns 0 = really holding it; -1 = nothing grabbed (claws already opened). */
static int grab_verified(void)
{
    if (gripper_grab() != 0) return -1;
    if (!GRIP_US_CHECK) return 0;   /* no ultrasonic check (config.h) */
    int before = gripper_us_median();
    move_straight(-GRIP_VERIFY_BACK_MM, DRIVE_MAX_SPEED / 3);
    int after = gripper_us_median();
    if (before < 0 || after < 0 || abs(after - before) > GRIP_VERIFY_TOL_MM) {
        LOG("main", "grab check failed: ultrasonic %d -> %d mm after backing %.0f mm (wall or something else, not in the claws)",
            before, after, GRIP_VERIFY_BACK_MM);
        gripper_open();
        return -1;
    }
    LOG("main", "grab verified: ultrasonic %d -> %d mm after backing %.0f mm", before, after, GRIP_VERIFY_BACK_MM);
    return 0;
}

/* Grab the object right in front of the robot (Test #1): first measure how far it is with the ultrasonic sensor, open the claws, drive straight to it, grab + check. Returns 0 = grabbed */
/* distance measuring for front: if too close (< FRONT_MIN_MM, usually the claws) or the false reading 326 (SEARCH_US_GHOST_*), wait a bit and measure again, at most 3 times */
static bool front_bad_reading(int d)
{
    return d >= 0 && (d < FRONT_MIN_MM || (d >= SEARCH_US_GHOST_LO_MM && d <= SEARCH_US_GHOST_HI_MM));
}

static int front_measure(void)
{
    int d = gripper_us_median();
    for (int i = 1; i < 3 && front_bad_reading(d); i++) {
        LOG("main", "front: reading %d mm looks wrong (too close or the 326 ghost), measure again (%d/3)", d, i + 1);
        sleep_ms(400);
        d = gripper_us_median();
    }
    return d;
}

static int front_grab(void)
{
    claws_for_looking();                   /* GRIP_LOOK_CLOSED: 0 = open the claws fully first, then measure; 1 = measure with the claws at the rest position */
    int d = front_measure();
    /* 2026-12-13: in this test there is always an object in front. Not seen at first → drive FRONT_STEP_MM forward and measure again, at most FRONT_STEP_MAX times.
     * "Not seen" includes: no reading / too far / the 326 false reading / too close (< FRONT_MIN_MM: usually the ultrasonic sees the longer claws, and the object is hidden behind them).
     * Measured: object at 30 cm, claws fully open still read 84 mm (the claws) → it used to just stop.
     * Remember a too-close reading (blocked): if after driving forward the reading is clearly closer = the object is now between the claws, grab right away. */
    int blocked = (d >= 0 && d < FRONT_MIN_MM) ? d : -1;
    bool inside = false;
    for (int step = 1; step <= FRONT_STEP_MAX; step++) {
        bool ghost = d >= SEARCH_US_GHOST_LO_MM && d <= SEARCH_US_GHOST_HI_MM;
        bool close = d >= 0 && d < FRONT_MIN_MM;
        if (!(ghost || close || d < 0 || d > FRONT_MAX_MM)) break;
        LOG("main", "front: no object seen (ultrasonic %d mm%s), drive %.0f mm forward and look again (%d/%d)",
            d, ghost ? ", 326 ghost" : close ? ", too close: probably the claws" : "", FRONT_STEP_MM, step, FRONT_STEP_MAX);
        move_result_t r = move_straight(FRONT_STEP_MM, SEARCH_APPROACH_SPEED);
        if (r != MOVE_OK) { LOG("main", "front: drive %s", move_result_str(r)); return -1; }
        d = front_measure();
        if (blocked >= 0 && d >= 0 && d < blocked - 20) {
            LOG("main", "front: reading dropped %d -> %d mm: the object is now between the claws", blocked, d);
            inside = true;
            break;
        }
        if (d >= 0 && d < FRONT_MIN_MM && blocked < 0) blocked = d;
    }
    if (!inside && d >= SEARCH_US_GHOST_LO_MM && d <= SEARCH_US_GHOST_HI_MM) {
        LOG("main", "front: still only the 326 ghost reading (%d mm) after %d steps -> stop", d, FRONT_STEP_MAX);
        return -1;
    }
    if (!inside && d >= 0 && d < FRONT_MIN_MM) {
        LOG("main", "front: still only %d mm after %d steps (the sensor sees the claws?) -> stop", d, FRONT_STEP_MAX);
        return -1;
    }
    if (d < 0 || d > FRONT_MAX_MM) {
        LOG("main", "front: still no object in front after %d steps (ultrasonic %d mm) -> stop", FRONT_STEP_MAX, d);
        return -1;
    }
    /* 2026-12-13: when far away, drive in steps: first drive to FRONT_RECHECK_MM from the object, measure again (this corrects driving off course and a wrong position estimate), then drive the rest */
    while (d > FRONT_RECHECK_MM + 50) {
        double step = d - FRONT_RECHECK_MM;
        LOG("main", "front: object about %d mm ahead, drive %.0f mm and measure again", d, step);
        move_result_t r = move_straight(step, SEARCH_APPROACH_SPEED);
        if (r != MOVE_OK) { LOG("main", "front: drive %s", move_result_str(r)); return -1; }
        int d2 = front_measure();
        int expect = (int)(d - step);                 /* after driving step, the object should be at this distance */
        /* 2026-12-13 measured: 349 → drove 149 → read 349 again (a wrong reading) → drove 149 again → read 40 = the object was actually already in front of the claws, but was treated as "gone".
         * Changed to: we really saw the object a moment ago and drove toward it, so
         *   - very close reading (< FRONT_MIN_MM) = the object is already in front of the sensor → grab right away
         *   - reading close to "what should be left" → use the new reading
         *   - anything else (false reading, no reading, didn't get closer) → don't trust this reading, continue with the distance from odometry */
        if (d2 >= 0 && d2 < FRONT_MIN_MM) {
            LOG("main", "front: object now only %d mm in front of the sensor (expected about %d) -> grab here", d2, expect);
            d = d2;
            break;
        }
        if (d2 >= 0 && !front_bad_reading(d2) && abs(d2 - expect) <= 100) {
            d = d2;
        } else {
            LOG("main", "front: reading %d mm does not match the %d mm expected after driving -> ignore it, use %d mm",
                d2, expect, expect);
            d = expect;
        }
    }
    /* 2026-12-13: stop driving when the object is at the "grab gap" in front of the sensor = GRAB_REACH − US_OFFSET − radius (about 3 cm).
     * Pressed against the sensor it actually can't be read (the sensor is 1 cm higher than the object). A reading already ≤ GRIP_US_HAS_MM = already in the claws */
    double gap = GRAB_REACH_MM - US_OFFSET_MM - OBJ_RADIUS_MM;
    double go = (double)d - gap;
    if (go < 0) go = 0;
    if (GRIP_LOOK_CLOSED && gripper_open() != 0) LOG("main", "front: WARNING gripper_open failed");   /* open only after measuring */
    LOG("main", "front: object about %d mm ahead, drive %.0f mm", d, go);
    if (go > 0) {
        move_result_t r = move_straight(go, SEARCH_APPROACH_SPEED);
        if (r != MOVE_OK) { LOG("main", "front: drive %s", move_result_str(r)); return -1; }
    }
    int g = grab_verified();
    LOG("main", "front: %s", g == 0 ? "GRABBED" : "missed");
    return g;
}

/* Test command frontcenter: grab the object right in front → place it in the centre circle. The robot must be placed at the start position (START_X/Y in config.h) so the program knows where it is */
static void front_center_test(void)
{
    if (front_grab() != 0) return;
    move_result_t r = place_center();
    LOG("main", "frontcenter: %s", move_result_str(r));
}

/* ====================================================================== */
/* 前方優先搜尋（2026-12-14）。全部寫在 main.c，不動 search.c / movement.c。
 *
 *   在同一個點，依這個順序一段一段原地轉著掃，哪一段先看到物體就停（回傳那一段裡最近的）：
 *       ① 正前方  −45° … +45°     （約 2 s）
 *       ② 左前到左側 +45° … +135°  （接著①繼續往左轉，不用回頭）
 *       ③ 右前到右側 −45° … −135°  （轉回正前方右側再往右掃，約 180° 空轉）
 *       ④ 後方    −135° … −225°   （接著③繼續往右轉）
 *     角度都是相對「前方」= 開場車頭朝的方向（FTH(START_THETA_DEG)，往場地中間 / 打擊物那邊）。一個點四段都沒有，才開到下一個觀測點再掃一次。
 *   觀測點順序：先 SEARCH_P1_POINTS（打擊物那一側），之後全場蛇行（同 search.c 的階段 2，格距 SEARCH_STEP_MM）。
 *   轉的時候車體（含爪子）如果會碰到牆或超過停車線，這一段就只轉到安全的角度為止，剩下的不轉（改去下一個點掃）。
 *   物體 / 牆的判斷跟 search.c 一樣（預期牆距 ray-cast、寬度、離牆離中線），但是自己的一份，改參數只影響這裡。
 *   USE_FRONT_FIRST = 0 → 退回 search.c 的 search_find()（整圈 360° 掃）。
 * ====================================================================== */
#define USE_FRONT_FIRST      1
#define FF_FRONT_HALF_DEG    45.0
#define FF_SIDE_END_DEG      135.0
#define FF_REAR_END_DEG      225.0
#define FF_MAX_SAMPLES       500
#define FF_BODY_MARGIN_MM    30.0     /* 轉圈時車體離牆至少這麼遠 */

typedef struct { double th, sx, sy, d; bool obj; } ff_sample_t;
static ff_sample_t ff_buf[FF_MAX_SAMPLES];
static int  ff_n;
static struct { double x, y; int fails; } ff_failed[16];
static int  ff_n_failed;
static int  ff_obs_idx;
static int  ff_scans;

static double ff_raycast(double sx, double sy, double th_deg)
{
    double c = cos(DEG2RAD(th_deg)), s = sin(DEG2RAD(th_deg)), best = 1e9;
    if (c > 1e-6)  best = fmin(best, (FIELD_WIDTH_MM - sx) / c);
    if (c < -1e-6) best = fmin(best, -sx / c);
    if (s > 1e-6)  best = fmin(best, (FIELD_LENGTH_MM - sy) / s);
    if (s < -1e-6) best = fmin(best, -sy / s);
    return best;
}

static double ff_expected_wall(double sx, double sy, double th_deg)
{
    double m = 1e9;
    for (double a = -US_BEAM_HALF_DEG; a <= US_BEAM_HALF_DEG + 1e-9; a += 2.0)
        m = fmin(m, ff_raycast(sx, sy, th_deg + a));
    return m;
}

static double ff_ymax_body(void) { return MIDLINE_Y_MM - MIDLINE_STOP_MM - 40.0; }

/* 車頭朝 th 時，車體四個角（爪子前角、車尾角）是不是都在場地內、沒超過停車線 */
static bool ff_pose_clear(double x, double y, double th_deg)
{
    const double c = cos(DEG2RAD(th_deg)), s = sin(DEG2RAD(th_deg));
    const double fx[4] = { ROBOT_FRONT_MM, ROBOT_FRONT_MM, -ROBOT_BACK_MM, -ROBOT_BACK_MM };
    const double fy[4] = { ROBOT_HALF_WIDTH_MM, -ROBOT_HALF_WIDTH_MM, ROBOT_HALF_WIDTH_MM, -ROBOT_HALF_WIDTH_MM };
    for (int i = 0; i < 4; i++) {
        double px = x + fx[i] * c - fy[i] * s, py = y + fx[i] * s + fy[i] * c;
        if (px < FF_BODY_MARGIN_MM || px > FIELD_WIDTH_MM - FF_BODY_MARGIN_MM) return false;
        if (py < FF_BODY_MARGIN_MM || py > ff_ymax_body()) return false;
    }
    return true;
}

/* 從車頭 from_deg 開始往 span_deg 方向（正 = 逆時針）轉，最多能安全轉多少度（每 3° 檢查一次） */
static double ff_safe_span(double x, double y, double from_deg, double span_deg)
{
    const double step = span_deg >= 0 ? 3.0 : -3.0;
    double a = 0;
    while (fabs(a) < fabs(span_deg)) {
        double nx = fabs(a + step) > fabs(span_deg) ? span_deg : a + step;
        if (!ff_pose_clear(x, y, from_deg + nx)) break;
        a = nx;
    }
    return fabs(a);
}

static double ff_max_obj_y(void)
{
    return MIDLINE_Y_MM - MIDLINE_STOP_MM - (ROBOT_FRONT_MM - GRAB_REACH_MM) - 10.0;
}

static bool ff_in_area(double ox, double oy)
{
    return ox > SEARCH_EDGE_MARGIN_MM && ox < FIELD_WIDTH_MM - SEARCH_EDGE_MARGIN_MM &&
           oy > SEARCH_EDGE_MARGIN_MM && oy < ff_max_obj_y();
}

static bool ff_is_failed(double x, double y)
{
    for (int i = 0; i < ff_n_failed; i++)
        if (ff_failed[i].fails >= 2 && hypot(x - ff_failed[i].x, y - ff_failed[i].y) < SEARCH_FAIL_RADIUS_MM) return true;
    return false;
}

static void ff_mark_failed(const search_target_t *t)
{
    search_mark_failed(t);          /* search.c 的記錄也要更新，search_goto 才不會又往那裡走 */
    for (int i = 0; i < ff_n_failed; i++)
        if (hypot(t->x - ff_failed[i].x, t->y - ff_failed[i].y) < SEARCH_FAIL_RADIUS_MM) { ff_failed[i].fails++; return; }
    if (ff_n_failed < 16) { ff_failed[ff_n_failed].x = t->x; ff_failed[ff_n_failed].y = t->y; ff_failed[ff_n_failed].fails = 1; ff_n_failed++; }
}

static bool ff_classify(const ff_sample_t *q)
{
    if (q->d < 0 || q->d > SEARCH_MAX_RANGE_MM) return false;
    if (q->d >= SEARCH_US_GHOST_LO_MM && q->d <= SEARCH_US_GHOST_HI_MM) return false;   /* 2026-12-13：真機固定出現的假讀值 326 */
    if (q->d > ff_expected_wall(q->sx, q->sy, q->th) - SEARCH_WALL_MARGIN_MM) return false;   /* 是牆 */
    double ox = q->sx + (q->d + OBJ_RADIUS_MM) * cos(DEG2RAD(q->th));
    double oy = q->sy + (q->d + OBJ_RADIUS_MM) * sin(DEG2RAD(q->th));
    return ff_in_area(ox, oy);
}

static bool ff_wait_safety(void)
{
    while (drive_override_active() && !game_is_over() && system_running()) sleep_ms(20);
    return !game_is_over() && system_running();
}

/* 從現在的車頭方向原地轉 span_deg（正 = 逆時針），邊轉邊把超音波讀值加進 ff_buf。回傳轉了幾度（有符號），-999 = 結束 */
static double ff_sweep(double span_deg, bool *complete)
{
    *complete = false;
    if (!ff_wait_safety()) return -999;
    const int    dir  = span_deg >= 0 ? 1 : -1;
    const double span = fabs(span_deg);
    const double h0   = position_heading_cont();
    const double rate = 2.0 * SEARCH_SCAN_SPEED * MM_PER_COUNT / AXLE_TRACK_MM;   /* rad/s */
    const uint64_t t0 = now_ms();
    const uint64_t timeout = (uint64_t)(DEG2RAD(span) / rate * 2000.0) + 2000;

    sensor_snapshot_t s;
    state_get_sensors(&s);
    uint32_t seq = s.seq, us_seq = s.us_seq;
    double best_turned = 0;
    uint64_t progress_t = t0;
    int near_hits = 0;
    double turned = 0;
    pose_t p;

    for (;;) {
        if (game_is_over() || !system_running()) { drive_stop(STOP_BRAKE); return -999; }
        if (drive_set(-dir * SEARCH_SCAN_SPEED, dir * SEARCH_SCAN_SPEED) != 0) { LOG("find", "sweep interrupted (safety)"); break; }
        if (!state_wait_sensors(seq, &s, 100)) continue;
        seq = s.seq;

        turned = (position_heading_cont() - h0) * dir;
        uint64_t now = now_ms();
        if (turned >= span) { *complete = true; break; }
        if (turned > best_turned + 1.0) { best_turned = turned; progress_t = now; }
        else if (now - progress_t > 800) { LOG("find", "sweep stalled at %.0f deg (hit something?)", turned); break; }
        if (now - t0 > timeout) { LOG("find", "sweep timeout"); break; }

        if (s.us_seq == us_seq || ff_n >= FF_MAX_SAMPLES) continue;
        us_seq = s.us_seq;
        position_get(&p);
        ff_sample_t *q = &ff_buf[ff_n++];
        q->th = p.theta;
        q->sx = p.x + US_OFFSET_MM * cos(DEG2RAD(p.theta));
        q->sy = p.y + US_OFFSET_MM * sin(DEG2RAD(p.theta));
        q->d  = s.us_mm;
        q->obj = ff_classify(q);
        /* 連續 2 筆都是很近的物體才停：爪子再轉過去會把它撞走 */
        near_hits = (q->obj && US_OFFSET_MM + q->d + OBJ_RADIUS_MM < SEARCH_STANDOFF_MM) ? near_hits + 1 : 0;
        if (near_hits >= 2) { LOG("find", "object close (%.0f mm) at %.0f deg, stop turning", q->d, q->th); break; }
    }
    drive_stop(STOP_BRAKE);
    sleep_ms(100);
    return (position_heading_cont() - h0);
}

static bool ff_make_candidate(int a, int b, double step_deg, search_target_t *out)
{
    int hits = 0, imin = a;
    double sx = 0, sy = 0;
    for (int i = a; i <= b; i++) {
        if (!ff_buf[i].obj) continue;
        hits++;
        sx += ff_buf[i].sx; sy += ff_buf[i].sy;
        if (ff_buf[i].d < ff_buf[imin].d || !ff_buf[imin].obj) imin = i;
    }
    if (hits < SEARCH_MIN_HITS) return false;
    sx /= hits; sy /= hits;
    double dth     = wrap_deg(ff_buf[b].th - ff_buf[a].th);
    double bearing = ff_buf[a].th + dth / 2.0;
    double span    = fabs(dth) + step_deg;
    double d       = ff_buf[imin].d;
    double width   = d * DEG2RAD(fmax(0.0, span - 2.0 * US_BEAM_HALF_DEG));
    double ox = sx + (d + OBJ_RADIUS_MM) * cos(DEG2RAD(bearing));
    double oy = sy + (d + OBJ_RADIUS_MM) * sin(DEG2RAD(bearing));
    if (width > SEARCH_MAX_OBJ_WIDTH_MM) { LOG("find", "  reject (%.0f, %.0f): %.0f mm wide (opponent robot?)", ox, oy, width); return false; }
    if (!ff_in_area(ox, oy)) return false;
    if (ff_is_failed(ox, oy)) { LOG("find", "  skip (%.0f, %.0f): failed to grab twice", ox, oy); return false; }
    pose_t p;
    position_get(&p);
    *out = (search_target_t){ ox, oy, hypot(ox - p.x, oy - p.y), width, hits };
    return true;
}

/* ff_buf 裡所有連續的物體讀值分成一段一段，回傳離輪軸最近的候選。0 = 沒有 */
static int ff_best_candidate(search_target_t *best)
{
    double step = 0;
    for (int i = 1; i < ff_n; i++) step += fabs(wrap_deg(ff_buf[i].th - ff_buf[i - 1].th));
    step = ff_n > 1 ? step / (ff_n - 1) : 2.0;
    if (step < 0.5) step = 2.0;

    int found = 0, start = -1, last = -1;
    search_target_t c;
    for (int k = 0; k <= ff_n; k++) {
        bool o = k < ff_n && ff_buf[k].obj;
        if (o) {
            if (start >= 0 && fabs(ff_buf[k].d - ff_buf[last].d) > 100.0) {
                if (ff_make_candidate(start, last, step, &c) && (!found || c.range_mm < best->range_mm)) { *best = c; found = 1; }
                start = -1;
            }
            if (start < 0) start = k;
            last = k;
            continue;
        }
        bool single_gap = k == last + 1 && k + 1 < ff_n && ff_buf[k + 1].obj;
        if (start >= 0 && !single_gap) {
            if (ff_make_candidate(start, last, step, &c) && (!found || c.range_mm < best->range_mm)) { *best = c; found = 1; }
            start = -1;
        }
    }
    return found;
}

/* 在目前位置依 ①前 ②左 ③右 ④後 掃。1 = 找到；0 = 這個點看不到；-1 = 時間到 */
static int ff_scan_here(search_target_t *out)
{
    pose_t p;
    position_get(&p);
    /* 「正前方」= 開場車頭朝的方向（往場地中間、打擊物那邊），不是現在車頭朝哪。
     * 開場撞牆 / 超音波校正後車頭會朝底線（−90°），所以不能用現在的車頭當前方 */
    const double x = p.x, y = p.y, th0 = FTH(START_THETA_DEG);
    double rel = wrap_deg(p.theta - th0);   /* 現在的車頭相對「前方」 */
    ff_scans++;
    LOG("find", "scan #%d at (%.0f, %.0f) th=%.0f, %d s left", ff_scans, x, y, th0, game_time_left_ms() / 1000);

    /* 每一段：從 from 掃到 to（相對角度）；arm 換邊時清掉緩衝區 */
    static const struct { double from, to; const char *name; int arm; } sec[] = {
        { -FF_FRONT_HALF_DEG,  FF_FRONT_HALF_DEG, "front", 0 },
        {  FF_FRONT_HALF_DEG,  FF_SIDE_END_DEG,   "left",  0 },
        { -FF_FRONT_HALF_DEG, -FF_SIDE_END_DEG,   "right", 1 },
        { -FF_SIDE_END_DEG,   -FF_REAR_END_DEG,   "rear",  1 },
    };
    int arm_dead[2] = { 0, 0 };           /* 這一邊被牆擋住，後面的段不用試 */
    int cur_arm = -1;

    for (size_t i = 0; i < sizeof sec / sizeof sec[0]; i++) {
        if (arm_dead[sec[i].arm]) continue;
        if (sec[i].arm != cur_arm) { ff_n = 0; cur_arm = sec[i].arm; }

        /* 轉到這一段的起點 */
        double go = wrap_deg(sec[i].from - rel);
        if (fabs(go) > 1.0) {
            double ok = ff_safe_span(x, y, th0 + rel, go);
            if (ok < fabs(go) - 1.0) { LOG("find", "  %s: can't turn there (body would hit a fence), skip", sec[i].name); arm_dead[sec[i].arm] = 1; continue; }
            move_result_t r = move_turn(go, TURN_MAX_SPEED);
            if (r == MOVE_ABORT_GAMEOVER) return -1;
            rel = sec[i].from;
        }
        /* 掃這一段，遇到牆就只掃到安全的角度為止 */
        double want = sec[i].to - sec[i].from;
        double ok   = ff_safe_span(x, y, th0 + rel, want);
        double span = want >= 0 ? ok : -ok;
        if (ok < fabs(want) - 1.0) { LOG("find", "  %s: only %.0f of %.0f deg are clear of fences", sec[i].name, ok, fabs(want)); arm_dead[sec[i].arm] = 1; }
        if (ok < 15.0) continue;
        bool complete;
        double turned = ff_sweep(span, &complete);
        if (turned < -990) return -1;
        rel += turned;
        LOG("find", "  %s sector: %d readings so far", sec[i].name, ff_n);

        if (ff_best_candidate(out)) {
            LOG("find", "  found in the %s sector: (%.0f, %.0f) range %.0f width %.0f", sec[i].name, out->x, out->y, out->range_mm, out->width_mm);
            return 1;
        }
        if (!complete) arm_dead[sec[i].arm] = 1;     /* 被打斷（碰到東西 / 安全接管）→ 別再往這個方向硬轉 */
    }
    LOG("find", "  nothing in this spot (%d readings in the last arm)", ff_n);
    return 0;
}

static void ff_next_obs_point(double *x, double *y)
{
    static const double p1[][2] = SEARCH_P1_POINTS;
    const int n1 = sizeof p1 / sizeof p1[0];
    double xmin = hypot(ROBOT_FRONT_MM, ROBOT_HALF_WIDTH_MM) + 20.0, xmax = FIELD_WIDTH_MM - xmin;
    double ymin = xmin, ymax = ff_ymax_body() - hypot(ROBOT_FRONT_MM, ROBOT_HALF_WIDTH_MM);
    if (ff_obs_idx < n1) {
        *x = FX(p1[ff_obs_idx][0]); *y = p1[ff_obs_idx][1];
    } else {
        int nx = (int)ceil((xmax - xmin) / SEARCH_STEP_MM) + 1, ny = (int)ceil((ymax - ymin) / SEARCH_STEP_MM) + 1;
        int k = (ff_obs_idx - n1) % (nx * ny), row = k / nx, col = k % nx;
        if (row % 2) col = nx - 1 - col;
        *x = FX(xmin + (xmax - xmin) * (nx > 1 ? (double)col / (nx - 1) : 0.5));
        *y = ymin + (ymax - ymin) * (ny > 1 ? (double)row / (ny - 1) : 0.5);
    }
    *x = clampd(*x, xmin, xmax);
    *y = clampd(*y, ymin, ymax);
    ff_obs_idx++;
}

/* 找一個物體：0 = 找到（*out）；-1 = 時間到 / 結束。比賽和測試指令都呼叫這個 */
static int find_object(search_target_t *out)
{
#if !USE_FRONT_FIRST
    return search_find(out);
#else
    while (ff_wait_safety()) {
        int r = ff_scan_here(out);
        if (r < 0) return -1;
        if (r > 0) return 0;
        double gx, gy;
        ff_next_obs_point(&gx, &gy);
        LOG("find", "go to observation point (%.0f, %.0f)", gx, gy);
        move_result_t m = search_goto(gx, gy, false);
        if (m == MOVE_ABORT_GAMEOVER) return -1;
        if (m == MOVE_STALLED) move_straight(-100.0, DRIVE_MAX_SPEED / 2);   /* 爪子頂到牆：先退開再試下一個點 */
        else if (m != MOVE_OK) LOG("find", "goto: %s, scan from where we are", move_result_str(m));
    }
    return -1;
#endif
}

/* 測試 #4（2026-12-14）：物體擺在車子正前方 → 夾 → 在起始位置就地放下 → 打到起始區目標。
 * 車子要擺在起始位置（跟 frontcenter 一樣，不先撞牆校正，物體離爪子的距離才不會變）。 */
static void test4_front_strike(void)
{
    print_pose("start");
    if (front_grab() != 0) return;
    move_result_t r = place_and_strike(false);
    LOG("main", "test4: %s", move_result_str(r));
}

/* 測試 #5（2026-12-14）：從起始位置出發 → 自己找物體 → 夾 → 打到起始區目標（不放中心圓，跟 run 不同）。
 * 打完或失敗 3 次就結束，不會無限重試。 */
static void test5_search_strike(void)
{
    print_pose("start");
    start_from_wall();

    int tries = 0;
    while (!game_is_over() && system_running() && tries < 3) {
        claws_for_looking();

        search_target_t t;
        if (find_object(&t) != 0) break;    /* 時間到 */
        LOG("main", "target at (%.0f, %.0f), %d s left", t.x, t.y, game_time_left_ms() / 1000);

        move_result_t r = search_approach(&t);
        if (r == MOVE_ABORT_GAMEOVER) break;
        if (r != MOVE_OK) { LOG("main", "approach: %s, search again", move_result_str(r)); tries++; continue; }

        if (grab_verified() != 0) {
            LOG("main", "missed at (%.0f, %.0f), search again", t.x, t.y);
            ff_mark_failed(&t);
            tries++;
            continue;
        }
        r = place_and_strike(true);
        if (r == MOVE_ABORT_GAMEOVER) break;
        if (r != MOVE_OK) { LOG("main", "place/strike failed: %s, search again", move_result_str(r)); tries++; continue; }
        LOG("main", "test5 done: shot fired, %d s left", game_time_left_ms() / 1000);
        return;
    }
    LOG("main", "test5: nothing fired");
}

/* Test commands place / center (2026-12-12): start from the start area like in the game → side wall alignment → find an object → grab →
 *   place : drive the axle to (PLACE_AXLE_X, PLACE_AXLE_Y) and drop it → reverse PLACE_BACKOFF_MM
 *   center: place it in the centre circle (Test #3) → reverse PLACE_BACKOFF_MM
 * Ends after one successful drop, no strike (can be tested even before the club is fitted). */
static void place_test(bool center)
{
    print_pose("start");
    start_from_wall();

    while (!game_is_over() && system_running()) {
        claws_for_looking();

        search_target_t t;
        if (find_object(&t) != 0) break;    /* time is up */
        LOG("main", "target at (%.0f, %.0f), %d s left", t.x, t.y, game_time_left_ms() / 1000);

        move_result_t r = search_approach(&t);
        if (r == MOVE_ABORT_GAMEOVER) break;
        if (r != MOVE_OK) { LOG("main", "approach: %s, search again", move_result_str(r)); continue; }

        if (grab_verified() != 0) {
            LOG("main", "missed at (%.0f, %.0f), search again", t.x, t.y);
            ff_mark_failed(&t);
            continue;
        }

        if (center) {
            r = place_center();
            if (r == MOVE_ABORT_GAMEOVER) break;
            if (r != MOVE_OK) { LOG("main", "center failed: %s, search again", move_result_str(r)); continue; }
            LOG("main", "center test done, %d s left", game_time_left_ms() / 1000);
            return;
        }
        double hd, ox, oy;
        r = place_object(true, &hd, &ox, &oy);
        if (r == MOVE_ABORT_GAMEOVER) break;
        if (r != MOVE_OK) { LOG("main", "place failed: %s, search again", move_result_str(r)); continue; }

        r = move_straight(-PLACE_BACKOFF_MM, DRIVE_MAX_SPEED / 2);
        print_pose("backed off");
        LOG("main", "place test done: object left at (%.0f, %.0f), back off %.0f mm -> %s, %d s left",
            ox, oy, PLACE_BACKOFF_MM, move_result_str(r), game_time_left_ms() / 1000);
        return;
    }
    LOG("main", "place test: nothing placed");
}

/* 2026-12-09: no longer picks up at fixed coordinates, finds objects with the ultrasonic sensor instead (search.c).
 * For now it does one thing: find → grab → drop at parking spot 1 → at parking spot 2 hit it with the side club toward the opponent's starting area. */
/* 2026-12-19: at the end of the game drive back to the start area (the "origin"), facing the start heading.
 * Goes around objects it has seen; a blocked path backs off the other way (move_straight_escape) and one retry is made. */
static int return_home(void)
{
    LOG("main", "going home, %d s left", game_time_left_ms() / 1000);
    const double hx = FX(HOME_X_MM), hy = START_Y_MM;
    for (int attempt = 0; attempt < 3 && !game_is_over() && system_running(); attempt++) {
        move_result_t r = search_goto(hx, hy, false);
        if (r == MOVE_OK) {
            move_turn_to(FTH(START_THETA_DEG), TURN_MAX_SPEED);
            print_pose("home");
            return 0;
        }
        LOG("main", "home: goto -> %s%s", move_result_str(r), attempt < 2 ? ", trying again" : "");
        if (r == MOVE_ABORT_GAMEOVER) break;
    }
    return -1;
}

static void strategy_run(void)
{
    print_pose("start");
    /* At the start the front faces 0° (toward the middle of the field), and the rear is only a few cm from the side wall of the start area:
     * START_WALL_ALIGN = 1: reverse straight into the side wall to correct x and heading, no turning needed, and it doesn't pass the back row of objects.
     * Either way, it then drives ~5 cm forward away from the wall and stops at x ≈ 170. */
    start_from_wall();

    int shots = 0;
    bool center_done = false;   /* 2026-12-12: the first object grabbed goes to the centre circle, only the later ones are struck */
    while (!game_is_over() && system_running()) {
        if (game_time_left_ms() < RETURN_RESERVE_MS) { LOG("main", "only %d s left: stop looking for objects, go home", game_time_left_ms() / 1000); break; }
        claws_for_looking();                /* 2026-12-13: the sensor can only see ahead with the claws at the rest position; search_approach opens them when close to the object */

        search_target_t t;
        if (find_object(&t) != 0) break;    /* time is up */
        LOG("main", "target at (%.0f, %.0f), %d s left", t.x, t.y, game_time_left_ms() / 1000);

        move_result_t r = search_approach(&t);
        if (r == MOVE_ABORT_GAMEOVER) break;
        if (r != MOVE_OK) { LOG("main", "approach: %s, search again", move_result_str(r)); continue; }

        if (grab_verified() != 0) {
            LOG("main", "missed at (%.0f, %.0f), search again", t.x, t.y);
            ff_mark_failed(&t);
            continue;
        }
        if (!center_done) {
            move_result_t cr = place_center();
            if (cr == MOVE_ABORT_GAMEOVER) break;
            if (cr != MOVE_OK) { LOG("main", "center failed: %s, search again", move_result_str(cr)); continue; }
            center_done = true;
            LOG("main", "center target done, %d s left", game_time_left_ms() / 1000);
            continue;
        }
        move_result_t sr = place_and_strike(true);
        if (sr == MOVE_ABORT_GAMEOVER) break;
        if (sr != MOVE_OK) { LOG("main", "place/strike failed: %s, search again", move_result_str(sr)); continue; }
        shots++;
        LOG("main", "shot #%d done, %d scans so far", shots, search_scan_count());
    }
    LOG("main", "game over: %d shots, %d scans", shots, search_scan_count());
    if (!game_is_over() && system_running()) return_home();
}

/* ------------------------------------------------------------------ */

static void usage(const char *prog)
{
    printf("usage: %s [-s L|R] [-t sec] [-d sec] [-n] [-y] <command> [arg] [arg2]\n"
           "  -s L|R   which side our start area is on, seen from our back line facing the midline\n"
           "           L = on our left (like Robot 1 in the rules), R = on our right (default: config.h)\n"
           "  -t sec   game duration (default %d)\n"
           "  -n       disable midline safety (bench tests only!)\n"
           "  -y       don't wait for ENTER before starting\n"
           "  -d sec   start after a countdown of sec seconds, no keyboard needed (default 10 s when there is no terminal)\n"
           "commands:\n"
           "  run              full game (default); at the end it drives back to the start area\n"
           "  home             drive back to the start area (HOME_X_MM, START_Y_MM) and face the start heading\n"
           "  escape <mm>      drive; if blocked %d s, back off the other way (try it against a fence)\n"
           "  sensors [sec]    print sensor values (default 5 s)\n"
           "  straight <mm>    drive straight (negative = backward)\n"
           "  turn <deg>       turn in place (positive = left / CCW)\n"
           "  square <mm>      drive a square, check odometry drift\n"
           "  wall             align against our back wall\n"
           "  us               ultrasonic position correction\n"
           "  grip             open, grab, release (claws must start fully closed)\n"
           "  launch [n] [pct] calibrate the golf club, swing n times (default 1) at pct %% power (default LAUNCH_POWER_PCT)\n"
           "  strike           drive 30 cm, grab, then place + side-step + fire here (put an object in the claws)\n"
           "  search           find one object with the ultrasonic sensor and grab it\n"
           "  place            like run, but no strike: find, grab, put it down at (PLACE_AXLE_X, PLACE_AXLE_Y), back off 15 cm\n"
           "  center           find, grab, put it in the center target, back off 15 cm (Test #3)\n"
           "  front            grab an object placed right in front of the robot (Test #1)\n"
           "  test4            grab the object right in front, then send it to the starting-area target (Test #4)\n"
           "  test5            find an object, grab it, send it to the starting-area target (Test #5)\n"
           "  frontcenter      grab the object in front, then put it in the center target\n"
           "  midline          drive toward the midline, safety must stop it\n"
           "  timer            idle until game timer stops everything\n",
           prog, GAME_DURATION_S, BLOCK_ESCAPE_MS / 1000);
}

int main(int argc, char **argv)
{
    int duration = GAME_DURATION_S;
    bool midline = true, wait_enter = true;
    int start_delay = 0;
    int opt;
    while ((opt = getopt(argc, argv, "s:t:d:nyh")) != -1) {
        switch (opt) {
        case 's':
            if (optarg[0] == 'L' || optarg[0] == 'l')      g_field_side = SIDE_LEFT;
            else if (optarg[0] == 'R' || optarg[0] == 'r') g_field_side = SIDE_RIGHT;
            else { usage(argv[0]); return 1; }
            break;
        case 't': duration = atoi(optarg); break;
        case 'n': midline = false; break;
        case 'y': wait_enter = false; break;
        case 'd': start_delay = atoi(optarg); wait_enter = false; break;
        default: usage(argv[0]); return 1;
        }
    }
    const char *cmd = optind < argc ? argv[optind] : "run";
    double arg = optind + 1 < argc ? atof(argv[optind + 1]) : 0;
    double arg2 = optind + 2 < argc ? atof(argv[optind + 2]) : 0;   /* second argument (launch power %) */

    common_init();
    state_init();
    struct sigaction sa = { .sa_handler = on_signal };
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    LOG("main", "backend: %s, command: %s", hal_backend_name(), cmd);
    LOG("main", "field side: %s", field_side_str());
    if (hal_init() != 0) return 1;

    /* start while the robot is still: the gyro calibration is in sensors_start */
    if (sensors_start() != 0) { hal_shutdown(); return 1; }
    position_start(FX(START_X_MM), START_Y_MM, FTH(START_THETA_DEG));

    bool need_grip   = !strcmp(cmd, "run") || !strcmp(cmd, "grip") || !strcmp(cmd, "search") ||
                       !strcmp(cmd, "strike") || !strcmp(cmd, "place") || !strcmp(cmd, "center") ||
                       !strcmp(cmd, "front") || !strcmp(cmd, "frontcenter") ||
                       !strcmp(cmd, "test4") || !strcmp(cmd, "test5");
    bool need_launch = !strcmp(cmd, "run") || !strcmp(cmd, "launch") || !strcmp(cmd, "strike") ||
                       !strcmp(cmd, "test4") || !strcmp(cmd, "test5");
    if (need_grip) gripper_init();
    if (need_launch) launcher_init();

    const bool game_cmd = !strcmp(cmd, "run") || !strcmp(cmd, "place") || !strcmp(cmd, "center") ||
                          !strcmp(cmd, "test4") || !strcmp(cmd, "test5");
    if (game_cmd) {
        /* 2026-12-19: run without a keyboard (started from the brick menu): there is no terminal, so count down instead of waiting for ENTER */
        if (start_delay <= 0 && wait_enter && !isatty(STDIN_FILENO)) start_delay = 10;
        if (start_delay > 0) {
            for (int i = start_delay; i > 0 && system_running(); i--) { LOG("main", "starting in %d s - hands off the robot", i); sleep_ms(1000); }
        } else if (wait_enter) {
            printf(">>> press ENTER to start the game <<<\n");
            getchar();
        }
    }
    safety_start(midline);
    game_timer_start(duration);

    if (!strcmp(cmd, "run")) {
        strategy_run();
    } else if (!strcmp(cmd, "place")) {
        place_test(false);
    } else if (!strcmp(cmd, "center")) {
        place_test(true);
    } else if (!strcmp(cmd, "front")) {
        if (front_grab() == 0) {
            move_result_t r = move_straight(-FRONT_BACKOFF_MM, DRIVE_MAX_SPEED / 2);   /* reverse after grabbing */
            LOG("main", "front: backed off %.0f mm -> %s", FRONT_BACKOFF_MM, move_result_str(r));
        }
    } else if (!strcmp(cmd, "frontcenter")) {
        front_center_test();
    } else if (!strcmp(cmd, "home")) {
        return_home();
    } else if (!strcmp(cmd, "escape")) {
        move_result_t r = move_straight_escape(arg, DRIVE_MAX_SPEED / 2);
        LOG("main", "escape %.0f mm -> %s", arg, move_result_str(r));
        print_pose("end");
    } else if (!strcmp(cmd, "test4")) {
        test4_front_strike();
    } else if (!strcmp(cmd, "test5")) {
        test5_search_strike();
    } else if (!strcmp(cmd, "sensors")) {
        int n = arg > 0 ? (int)(arg * 2) : 10;      /* ./robot sensors 60 → print for 60 s (used to measure GYRO_SCALE) */
        for (int i = 0; i < n && system_running(); i++) {
            sensor_snapshot_t s;
            state_get_sensors(&s);
            sensors_print(&s);
            sleep_ms(500);
        }
    } else if (!strcmp(cmd, "straight")) {
        move_result_t r = move_straight(arg ? arg : 500, DRIVE_MAX_SPEED);
        LOG("main", "straight -> %s", move_result_str(r));
    } else if (!strcmp(cmd, "turn")) {
        move_straight(150, DRIVE_MAX_SPEED);  /* at the start position the rear is against the wall, move away first so it can turn */
        move_result_t r = move_turn(arg ? arg : 90, TURN_MAX_SPEED);
        LOG("main", "turn -> %s", move_result_str(r));
    } else if (!strcmp(cmd, "square")) {
        double side = arg ? arg : 300;
        move_straight(200, DRIVE_MAX_SPEED);  /* move away from the back line first, so it doesn't hit the wall on the way back */
        /* 2026-12-19: absolute headings (move_turn_to) like the game code, so the ±1° of each turn does not add up,
         * and the pose after every side / turn is logged to see which step goes crooked */
        pose_t p0;
        position_get(&p0);
        for (int i = 0; i < 4 && system_running(); i++) {
            char label[16];
            move_straight(side, DRIVE_MAX_SPEED);
            snprintf(label, sizeof label, "side %d", i + 1);
            print_pose(label);
            move_turn_to(wrap_deg(p0.theta - 90.0 * (i + 1)), TURN_MAX_SPEED);   /* go round clockwise, stay in our half */
            snprintf(label, sizeof label, "turn %d", i + 1);
            print_pose(label);
        }
    } else if (!strcmp(cmd, "wall")) {
        move_straight(200, DRIVE_MAX_SPEED);
        move_turn(25, TURN_MAX_SPEED);        /* deliberately a bit crooked, to see if hitting the wall corrects the heading */
        position_align_wall(WALL_SOUTH);
    } else if (!strcmp(cmd, "us")) {
        move_straight(300, DRIVE_MAX_SPEED);
        move_turn_to(-90, TURN_MAX_SPEED);    /* face our back line */
        position_us_correct(1.0, NULL);
    } else if (!strcmp(cmd, "grip")) {
        gripper_open();                        /* fully closed at the start, open first so it can grab something */
        sleep_ms(500);
        gripper_grab();
        sleep_ms(500);
        gripper_open();
    } else if (!strcmp(cmd, "launch")) {
        int n = arg > 0 ? (int)arg : 1;
        int pct = arg2 > 0 ? (int)arg2 : LAUNCH_POWER_PCT;   /* 2026-12-13: ./robot launch 3 60 = swing 3 times at 60% */
        for (int i = 0; i < n && system_running() && !game_is_over(); i++) {
            LOG("main", "launch %d/%d at %d%%", i + 1, n, pct);
            launcher_fire(pct);
            sleep_ms(2000);                                   /* 2 s: time to see where the object stops and measure the distance */
        }
    } else if (!strcmp(cmd, "strike")) {
        move_straight(300, DRIVE_MAX_SPEED);   /* at the start position the rear is against the wall, move away first so it can turn */
        gripper_grab();
        move_result_t r = place_and_strike(false);
        LOG("main", "strike -> %s", move_result_str(r));
    } else if (!strcmp(cmd, "search")) {
        move_straight(150, DRIVE_MAX_SPEED);   /* at the start position the rear is against the wall, turning in place gets stuck (STALLED), move away from the wall first */
        claws_for_looking();
        search_target_t t;
        if (find_object(&t) == 0) {
            LOG("main", "found (%.0f, %.0f) range %.0f", t.x, t.y, t.range_mm);
            move_result_t r = search_approach(&t);
            LOG("main", "approach -> %s", move_result_str(r));
            if (r == MOVE_OK) LOG("main", "grab -> %s", grab_verified() == 0 ? "OK" : "missed");
        }
    } else if (!strcmp(cmd, "midline")) {
        move_result_t r = move_straight(FIELD_LENGTH_MM, DRIVE_MAX_SPEED);   /* deliberately drive too far */
        LOG("main", "midline test -> %s (violations: %d)", move_result_str(r), safety_violation_count());
        print_pose("stopped");
        sleep_ms(1500);                        /* let the safety thread finish backing off */
    } else if (!strcmp(cmd, "timer")) {
        drive_set(150, 150);                   /* keep driving, wait for the timer to stop it */
        while (system_running() && !game_is_over()) sleep_ms(100);
    } else {
        usage(argv[0]);
    }
    print_pose("end");
    if (need_grip) gripper_park();             /* close the claws back to 0 (fully closed) so the assumption at the next start-up holds; must be before shutdown */

    /* ---- Clean-up: the order matters, first let every thread see the shutdown, then join ---- */
    system_request_shutdown();
    hal_stop_all(STOP_BRAKE);
    game_timer_stop();
    safety_stop();
    position_stop();
    sensors_stop();
    hal_shutdown();
    LOG("main", "bye");
    return 0;
}