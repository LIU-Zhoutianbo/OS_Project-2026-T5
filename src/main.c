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
        /* drive the axle to (PLACE_AXLE_X, PLACE_AXLE_Y) (changed to (250, 760) on 2026-12-12).
         * 2026-12-19 (Felix): field 2 has its own drop spot further from the wall, to shoot diagonally at robot 1's start area */
        const double px_r1 = g_field_side == SIDE_RIGHT ? PLACE2_AXLE_X_MM : PLACE_AXLE_X_MM;
        const double py    = g_field_side == SIDE_RIGHT ? PLACE2_AXLE_Y_MM : PLACE_AXLE_Y_MM;
        /* 2026-12-20 (Felix): field 2 too: correct x and the heading against our side wall before the drop, so the diagonal shot is aimed right */
        if (RECAL_BEFORE_DROP && position_since_wall() >= RECAL_SKIP_MM) {
            r = search_goto(FX(RECAL_ALIGN_X_MM), py, false);
            if (r == MOVE_OK && position_align_wall(g_field_side == SIDE_LEFT ? WALL_WEST : WALL_EAST) != 0)
                LOG("main", "place: wall align failed, go on with the current position");
        }
        r = search_goto(FX(px_r1), py, false);   /* 2026-12-19 (Felix): drive forward with the object, no reversing */   /* goes around other objects already seen */
        if (r == MOVE_STALLED) {
            /* common case: the object was grabbed next to a wall and the claws hit the wall when turning in place. Reverse away from the wall first and try again */
            LOG("main", "goto place spot: stalled, back off and retry");
            move_back_off(100.0, DRIVE_MAX_SPEED / 2);   /* holding the object */
            r = search_goto(FX(px_r1), py, false);   /* 2026-12-19 (Felix): drive forward with the object, no reversing */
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

/* 2026-12-19 (Felix): the robot was still rolling when the club swung (end pose 5 mm further). Hold the wheels and wait until nothing moves.
 * 2026-12-21 (Felix): it still swung too early. The log showed the heading still changing by 2 deg after the encoders had stopped (the body
 * turns although the wheels stand still), so now the heading must be steady too. Still = no change for STRIKE_STILL_MS, then extra_ms more. */
static void wait_still(unsigned extra_ms)
{
    drive_stop(STOP_HOLD);
    sensor_snapshot_t s;
    state_get_sensors(&s);
    int l = s.tacho_l, rr = s.tacho_r;
    double h = position_heading_cont();
    uint64_t t0 = now_ms(), still = t0;
    bool ok = false;
    while (now_ms() - t0 < STRIKE_STILL_MAX_MS && system_running() && !game_is_over()) {
        sleep_ms(10);
        state_get_sensors(&s);
        double hn = position_heading_cont();
        if (abs(s.tacho_l - l) > 2 || abs(s.tacho_r - rr) > 2 || fabs(hn - h) > 0.3) { l = s.tacho_l; rr = s.tacho_r; h = hn; still = now_ms(); }
        else if (now_ms() - still >= STRIKE_STILL_MS) { ok = true; break; }
    }
    if (!ok) LOG("main", "robot not completely still after %d ms, go on", STRIKE_STILL_MAX_MS);
    sleep_ms(extra_ms);
}

static int g_shot_nr;            /* strikes already done in this game: the next cube goes into another lane, see SHOT1_SIDE_MM */
static bool g_in_game;           /* strategy_run is running: touch the walls only after strike RECAL_AFTER_SHOT */
static int shot_slot(void) { return g_shot_nr < 2 ? g_shot_nr : 2; }

static double g_lane_out = -999; /* test: option -o 35 = object this many mm further out than the club centre, instead of config.h */
static double g_right_deg = -1;  /* test: option -a 8 = strike turned this much to the right instead of STRIKE1_RIGHT_DEG / STRIKE2_RIGHT_DEG */
static int g_power;              /* test: ./robot strike 1 85 = this power instead of config.h; 0 = config.h */

static void settle_and_fire(void)
{
    uint64_t t0 = now_ms();
    wait_still(STRIKE_SETTLE_MS);
    pose_t p;
    position_get(&p);
    LOG("main", "strike: robot still after %llu ms, pose (%.0f, %.0f) %.1f deg -> swing",
        (unsigned long long)(now_ms() - t0), p.x, p.y, p.theta);
    launcher_shoot(g_power > 0 ? g_power : g_field_side == SIDE_LEFT ? LAUNCH_POWER_PCT : LAUNCH_POWER2_PCT);
}

/* 2026-12-19 (Felix): put the object by the left wall, just before the midline (STRIKE_OBJ_X/Y_MM), and strike it parallel to the wall
 * (heading 90°). Only the axle centre must stay behind the midline. Left start side only (the club is on the robot's left).
 *   1. Drop: axle GRAB_REACH east of the object, front facing the wall (180°), open the claws.
 *   2. Strike spot T: the object is SWING_Y + STRIKE_LANE_OUT to the robot's left and the club head right behind it (heading 90°).
 *      T is only ~19 cm from the wall, where a full turn in place would hit it with the claws. So: back off east, drive south to P
 *      (far enough from the wall to turn), drive to Q = T − STRIKE_RUNUP_MM (the claws are still behind the object), make the small
 *      turn to exactly 90° (front swings away from the wall), drive straight north into T: the object passes along the left side. */
/* 2026-12-20: the way to the drop spot stayed blocked twice (opponent in the way): put the object down here and go on.
 * With the object in the claws the ultrasonic only sees the object, so searching while holding it is useless. It is found again later. */
static void give_up_object(void)
{
    LOG("main", "could not deliver the object, put it down here and search again");
    gripper_open();
    move_back_off(FRONT_BACKOFF_MM, DRIVE_EMPTY_SPEED);
}

static int g_wall_strike = -1;   /* 2026-12-19: -w 0 / -w 1 on the command line; -1 = default for the field (STRIKE_WALL_FIELD1/2) */

static move_result_t goto_drop(double x, double y)
{
    move_result_t r = search_goto(x, y, false);   /* 2026-12-19 (Felix): turn and drive forward with the object, never reverse there */
    if (r == MOVE_STALLED) {
        LOG("main", "goto drop spot: stalled, back off and retry");
        move_back_off(100.0, DRIVE_MAX_SPEED / 2);   /* holding the object */
        r = search_goto(x, y, false);
    }
    if (r != MOVE_OK) LOG("main", "goto drop spot: %s", move_result_str(r));
    return r;
}

/* 2026-12-19 (Felix, 2nd version): drop the object, back off, turn RIGHT to 90°, drive forward into the strike spot. No detour.
 *   After turning to 90° the object must be SIDE = SWING_Y + STRIKE_LANE_OUT to the robot's left. Turning keeps the distance
 *   axle → object (GRAB_REACH + back-off), so the drop heading h must satisfy  −cos h · (GRAB_REACH + back-off) = SIDE,
 *   i.e. the robot faces the wall diagonally (≈122°), not straight at it. The open claw tip must stay STRIKE_WALL_CLEAR_MM from
 *   the wall at that heading, which sets how close to the wall the object can go (≈ 10 cm centre, 8 cm gap). */
/* 2026-12-21 (Felix): the same route for both fields. The strike direction b is
 *   field 1: 90 deg, parallel to the west wall, into the opponent's start area
 *   field 2: diagonal (about 73 deg) at the opponent's start area. Parallel is impossible there: the club is on the left, the robot would have to stand in the wall
 * All steps are done relative to b: e_f = forward (along b), e_r = to the right of b. With b = 90 that is simply y and x. */
static move_result_t strike_at_wall(void)
{
    move_result_t r;
    pose_t p;
    const bool f1 = g_field_side == SIDE_LEFT;
    const double obj_y = f1 ? STRIKE_OBJ_Y_MM : STRIKE2_OBJ_Y_MM;      /* object centre when it is struck */
    static const double lane_side[2][3] = { SHOT1_SIDE_MM, SHOT2_SIDE_MM };
    const double shift = lane_side[f1 ? 0 : 1][shot_slot()];                       /* whole route this much further from our side wall */
    const double strike_x = f1 ? STRIKE_OBJ_X_MM + shift : STRIKE2_OBJ_X_MM - shift;
    const double b = f1 ? DEG2RAD(90.0 - (g_right_deg >= 0 ? g_right_deg : STRIKE1_RIGHT_DEG)) : atan2(AIM_Y_MM - obj_y, FX(AIM_X_MM) - STRIKE2_OBJ_X_MM) - DEG2RAD(LAUNCH_HEADING_OFFSET_DEG + (g_right_deg >= 0 ? g_right_deg : STRIKE2_RIGHT_DEG));
    const double fx = cos(b), fy = sin(b), rx = sin(b), ry = -cos(b);  /* e_f, e_r */
    const double lane = SWING_Y_MM + (g_lane_out > -100 ? g_lane_out : f1 ? STRIKE_LANE_OUT_MM : STRIKE2_LANE_OUT_MM);                /* object to the left when the club hits it */
    const double side = STRIKE_PUSH_TURN ? STRIKE_PASS_MM : lane;       /* object to the left while driving past it */
    const double ahead = SWING_X_MM + OBJ_RADIUS_MM + STRIKE_GAP_MM - strike_trim();   /* object centre ahead of the axle at the strike spot (negative = behind) */
    const double L = GRAB_REACH_MM + STRIKE_BACK_MM;
    const double h = b - DEG2RAD(90.0) + acos(-side / L);               /* drop heading, rad: about 31 deg to the left of b */
    const double ux = cos(h), uy = sin(h);
    /* the smooth push, relative to the object: at the contact the robot points to 90 + g, the object is 'lane' to its left and 'ahead' in front of the axle
     * -> the axle is at (cx, cy) from the object. Then the robot turns right in place back to 90: the axle stays there and the club carries the object to
     * (-lane, ahead) from the axle, so the object moves by (cx - lane, cy + ahead) */
    const double g = DEG2RAD(STRIKE_CURVE_DEG);
    const double cx = lane * cos(g) + ahead * sin(g), cy = lane * sin(g) - ahead * cos(g);
    /* open claw front-left tip: x = ox − GRAB_REACH·cos h + ROBOT_FRONT·cos h − HALF_WIDTH·sin h  ≥ STRIKE_WALL_CLEAR_MM */
    const double ox_min = STRIKE_WALL_CLEAR_MM - (ROBOT_FRONT_MM - GRAB_REACH_MM) * ux + ROBOT_HALF_WIDTH_MM * uy;
    /* where to drop it = where it is struck, minus the way the push moves it: (cx - lane) to the right, (cy + ahead) forward */
    const double push_r = STRIKE_PUSH_TURN ? cx - lane : 0.0, push_f = STRIKE_PUSH_TURN ? cy + ahead : 0.0;
    const double want_x = strike_x - push_r * rx - push_f * fx;
    const double ox = f1 ? fmax(want_x, ox_min + shift) : want_x, oy = obj_y - push_r * ry - push_f * fy;
    const double dx = ox - GRAB_REACH_MM * ux, dy = oy - GRAB_REACH_MM * uy;   /* drop axle */
    const double ay = dy - STRIKE_PREDROP_MM * uy;   /* line up on the drop heading here (far enough from the wall to turn) */
    if (g_lane_out > -100 || g_right_deg >= 0) LOG("main", "TEST options: -o %.0f, -a %.0f (negative = not used)", g_lane_out, g_right_deg);
    LOG("main", "strike: direction %.1f deg, drop heading %.1f deg, drop object at (%.0f, %.0f), drop axle (%.0f, %.0f)",
        RAD2DEG(b), RAD2DEG(h), ox, oy, dx, dy);

    print_pose("strike start");   /* 2026-12-21: compare with "front at grab": was the robot moved while the claws closed? */
    /* 2026-12-20 (Felix): the object goes 8 cm from the wall, so correct x and the heading exactly first: reverse into the west wall
     * (rear touch sensor), then drive to the line-up point */
    if (RECAL_BEFORE_DROP && position_since_wall() >= RECAL_SKIP_MM) {
        /* 2026-12-21 (Felix): no right turn after the grab. Already facing away from the wall (heading about 0)? Then reverse straight back to it. */
        position_get(&p);
        bool lined_up = false;
        const double wall_d = f1 ? p.x : FIELD_WIDTH_MM - p.x;             /* axle -> our side wall */
        if (fabs(wrap_deg(p.theta - FTH(0.0))) < 10.0 && wall_d < 750.0 && p.y > 240.0 && p.y < dy - 60.0 * uy) {
            r = wall_d > RECAL_ALIGN_X_MM ? move_straight(RECAL_ALIGN_X_MM - wall_d, DRIVE_MAX_SPEED) : MOVE_OK;
            if (r == MOVE_ABORT_GAMEOVER) return r;
            lined_up = r == MOVE_OK;
        }
        if (!lined_up && (r = goto_drop(FX(RECAL_ALIGN_X_MM), ay)) != MOVE_OK) return r;
        if (position_touch_wall(f1 ? WALL_WEST : WALL_EAST) < 0) LOG("main", "wall strike: wall align failed, go on with the current position");
        /* 2026-12-21: rear flat = drive straight on without a stop (the next leg starts at heading 0); not flat = first away from the wall, so it can turn */
        position_get(&p);
        if (fabs(wrap_deg(p.theta - FTH(0.0))) > 1.0) move_straight(50.0, 200);
    }
    /* 2026-12-21 (Felix): line up on the drop line at the y where the robot already is, so it drives straight on and then only turns left */
    position_get(&p);
    const double pre = clampd((dy - p.y) / uy, 60.0, 300.0);
    const double lx = dx - pre * ux;
    bool in_line = false;
    const double back = f1 ? p.x - lx : lx - p.x;                      /* the point is this far straight behind */
    if (fabs(wrap_deg(p.theta - FTH(0.0))) < 10.0 && back > 0 && back < 520.0 && fabs(p.y - (dy - pre * uy)) < 20.0) {
        /* the point is straight behind (object just grabbed, no wall touch needed): reverse to it instead of turning round twice */
        LOG("main", "wall strike: %.0f mm since the last wall touch, reverse %.0f mm and turn", position_since_wall(), back);
        r = move_straight(-back, DRIVE_MAX_SPEED);
        if (r == MOVE_ABORT_GAMEOVER) return r;
        in_line = r == MOVE_OK;
    }
    if (!in_line && (r = goto_drop(dx - pre * ux, dy - pre * uy)) != MOVE_OK) return r;
    if ((r = move_turn_to(RAD2DEG(h), TURN_MAX_SPEED)) != MOVE_OK) return r;
    position_get(&p);
    if ((r = move_straight((dx - p.x) * ux + (dy - p.y) * uy, STRIKE_SPEED)) != MOVE_OK) return r;
    position_get(&p);
    const double rox = p.x + GRAB_REACH_MM * cos(DEG2RAD(p.theta)), roy = p.y + GRAB_REACH_MM * sin(DEG2RAD(p.theta));
    print_pose("drop spot");
    gripper_release();   /* 2026-12-22: open only part of the way, the claws close again for the push anyway */
    LOG("main", "object placed at (%.0f, %.0f): centre %.0f mm from the %s wall, %.0f mm from the midline", rox, roy, f1 ? rox : FIELD_WIDTH_MM - rox, f1 ? "left" : "right", MIDLINE_Y_MM - roy);

    /* back off along the drop heading, turn right to b, drive forward */
    if ((r = move_straight(-STRIKE_BACK_MM, DRIVE_EMPTY_SPEED)) != MOVE_OK) return r;
    if (STRIKE_PUSH_TURN) gripper_move_empty(false);   /* 2026-12-21: fully closed, but does not wait: the claws close while the robot drives */
    else gripper_close();
    if ((r = move_turn_to(RAD2DEG(b), TURN_MAX_SPEED)) != MOVE_OK) return r;
    position_get(&p);
    const double left = (p.x - rox) * rx + (p.y - roy) * ry;              /* object is this far to the left */
    const double fwd = (rox - p.x) * fx + (roy - p.y) * fy;               /* and this far ahead of the axle */
    const double tf = fwd - ahead;                                /* drive this far until the club head touches the object */
    LOG("main", "wall strike: after the turn the object is %.0f mm to the left (want %.0f), drive %.0f mm forward",
        left, side, STRIKE_PUSH_TURN ? fwd + cy : tf);
    if (STRIKE_PUSH_TURN) {
        /* 2026-12-21 (Felix): one smooth drive, see STRIKE_PUSH_TURN in config.h. The left curve starts where it has to, so that it ends exactly at the contact */
        const double side_by = fmax(left - cx, 10.0);
        const double over = (rox - ox) * fx + (roy - oy) * fy;            /* dropped this much too far forward */
        const double up = fwd + cy - fmax(over - STRIKE_AXLE_EXTRA_MM, 0.0);
        double r1 = side_by / (1.0 - cos(g));
        double s0 = up - r1 * sin(g);
        if (s0 < 0) { s0 = 0; r1 = up / sin(g); }
        const curve_seg_t seg[2] = { { s0, 0 }, { r1 * g, STRIKE_CURVE_DEG } };
        LOG("main", "push turn: straight %.0f mm, left curve %.0f mm (radius %.0f), then turn right in place to %.0f with the object", s0, seg[1].len_mm, r1, RAD2DEG(b));
        if ((r = move_curve(seg, 2, STRIKE_SPEED, s0 + seg[1].len_mm - STRIKE_PRE_CONTACT_MM, STRIKE_PUSH_SPEED)) != MOVE_OK) return r;
        print_pose("contact");
        if ((r = move_turn_to(RAD2DEG(b), STRIKE_PUSH_SPEED)) != MOVE_OK) return r;
        if ((r = move_turn_fine(RAD2DEG(b))) != MOVE_OK) return r;
        position_get(&p);
        const double nox = p.x - lane * rx + ahead * fx, noy = p.y - lane * ry + ahead * fy;
        LOG("main", "object should now be at (%.0f, %.0f) = %.0f mm from the %s wall, %.0f mm from the midline", nox, noy,
            f1 ? nox : FIELD_WIDTH_MM - nox, f1 ? "left" : "right", MIDLINE_Y_MM - noy);
        print_pose("strike spot");
    } else {
        if ((r = move_straight(tf, STRIKE_SPEED)) != MOVE_OK) return r;
        position_get(&p);
        print_pose("strike spot");
        LOG("main", "strike spot: object to the left %.0f mm (want %.0f), heading %+.1f deg off",
            (p.x - rox) * rx + (p.y - roy) * ry, side, wrap_deg(p.theta - RAD2DEG(b)));
    }
    /* 2026-12-21 (Felix): the claws must be fully closed before the swing, an open left claw blocks the sliding object */
    if (STRIKE_PUSH_TURN && gripper_wait_empty() != 0) LOG("main", "wall strike: claws not fully closed");
    settle_and_fire();
    if (STRIKE_PUSH_TURN) gripper_move_empty(true);   /* already open them for the next object while driving on (2026-12-22: already while backing off) */
    move_back_off(STRIKE_LEAVE_MM, DRIVE_EMPTY_SPEED);   /* 2026-12-21: turning right here would bring a wheel too close to the midline (safety stop) */
    return MOVE_OK;
}

/* 2026-12-21 (Felix): only the rear touch sensor tells where a wall is, not the ultrasonic. y was never corrected (the robot came home 5 cm off), so
 * after every strike: drive STRIKE_AWAY_MM toward the middle of the field (away from the side wall), face the midline, reverse into the back wall. */
static void recal_y_at_back_wall(void)
{
    if (g_in_game) return;   /* 2026-12-22 (Felix): no back wall trip in a match (it cost ~19 s with the side wall); only the side wall touch around half time */
    if (!RECAL_Y_AFTER_STRIKE || game_time_left_ms() < 10000 || !system_running()) return;
    pose_t p;
    position_get(&p);
    if (move_turn_to(p.x < FIELD_WIDTH_MM / 2.0 ? 0.0 : 180.0, TURN_MAX_SPEED) != MOVE_OK) return;
    if (move_straight(STRIKE_AWAY_MM, DRIVE_EMPTY_SPEED) != MOVE_OK) return;
    if (move_turn_to(90.0, TURN_MAX_SPEED) != MOVE_OK) return;
    position_get(&p);
    const double before = p.y, fast = p.y - ROBOT_BACK_MM - 100.0;      /* fast until ~10 cm before the wall, then position_touch_wall goes on slowly */
    if (fast > 0 && move_straight(-fast, DRIVE_EMPTY_SPEED) != MOVE_OK) { LOG("main", "back wall: way blocked, y not corrected"); return; }
    int rc = position_align_wall(WALL_SOUTH);
    LOG("main", "back wall touch after the strike -> %s (started at y %.0f)", rc == 0 ? "y corrected" : "failed", before);
}

/* 2026-12-21 (Felix): x and heading too, with empty claws, before the next object is fetched (was: on the way to the strike with the object held) */
static void recal_x_at_side_wall(void)
{
    if (!RECAL_X_AFTER_STRIKE || !system_running()) return;
    pose_t p;
    position_get(&p);
    if (fabs(wrap_deg(p.theta - 90.0)) > 10.0) return;                 /* the back wall touch did not work */
    if (p.y < RECAL_X_AT_Y_MM && move_straight(RECAL_X_AT_Y_MM - p.y, DRIVE_EMPTY_SPEED) != MOVE_OK) return;
    if (move_turn_to(FTH(0.0), TURN_MAX_SPEED) != MOVE_OK) return;
    position_get(&p);
    const double before = p.x, d = g_field_side == SIDE_LEFT ? p.x : FIELD_WIDTH_MM - p.x, fast = d - ROBOT_BACK_MM - 80.0;
    if (fast > 0 && move_straight(-fast, DRIVE_EMPTY_SPEED) != MOVE_OK) { LOG("main", "side wall: way blocked, x not corrected"); return; }
    int rc = position_align_wall(g_field_side == SIDE_LEFT ? WALL_WEST : WALL_EAST);
    LOG("main", "side wall touch after the strike -> %s (started at x %.0f)", rc == 0 ? "x corrected" : "failed", before);
}

static move_result_t place_and_strike(bool go_to_spot)
{
    if (go_to_spot && g_wall_strike) {
        move_result_t wr = strike_at_wall();
        if (wr == MOVE_OK) recal_y_at_back_wall();
        return wr;
    }   /* the smooth route, both fields; -w 0 = the old one below */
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
    const double side = SWING_Y_MM + STRIKE_LANE_OUT_MM;   /* 2026-12-19: object lane a bit further out than the club head centre, so it doesn't rub the left wheel */
    double txm = ox - ahead * ux - side * nx;
    double tym = oy - ahead * uy - side * ny;

    r = move_straight(-LAUNCH_BACKOFF_MM, DRIVE_EMPTY_SPEED);   /* claws leave the object, so turning won't sweep it */
    if (r != MOVE_OK) return r;
    gripper_close();                          /* claws narrower: the object passes further from the claws on the left */

    r = move_turn_to(hd - 90.0, TURN_MAX_SPEED);                  /* turn right, front toward −n */
    if (r != MOVE_OK) return r;
    position_get(&p);
    r = move_straight((p.x - txm) * nx + (p.y - tym) * ny, DRIVE_EMPTY_SPEED);   /* drive right onto the lane line */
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
    settle_and_fire();
    move_back_off(STRIKE_LEAVE_MM, DRIVE_EMPTY_SPEED);   /* away from the midline before turning */
    recal_y_at_back_wall();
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
static move_result_t place_center(int slot)
{
    /* slot -1 = the middle of the circle (single tests). 2026-12-21: 0 / 1 = first / second cylinder, right / left of the middle (Robot 1 view), driven at
     * straight from behind, so the claws pass beside the other cylinder. The right one first: the second comes from the right too and stays behind it */
    /* 2026-12-22: more places for objects found by the last scan (Felix: everything found then goes to the circle) */
    static const double slots[][2] = CENTER_SLOTS;
    const int ns = (int)(sizeof slots / sizeof slots[0]);
    const double sdx = slot < 0 ? 0.0 : slots[slot % ns][0], sdy = slot < 0 ? 0.0 : slots[slot % ns][1];
    const double sx = CENTER_TARGET_X_MM + sdx;
    double ax = FX(slot < 0 ? CENTER_AXLE_X_MM : sx), ay = CENTER_AXLE_Y_MM + sdy;
    double cx = FX(slot < 0 ? CENTER_TARGET_X_MM : sx), cy = CENTER_TARGET_Y_MM + sdy;
    pose_t p;
    position_get(&p);
    move_result_t r;
    if (CENTER_DIRECT && p.y < ay - 50.0) {
        /* 2026-12-22 (Felix): straight to the place, then turn toward the circle: one turn less, and from P3 the first turn goes left (shorter way).
         * Was: drive to a point 15 cm below the place, turn to 90 deg, drive up, turn toward the circle */
        r = search_goto(ax, ay, false);
        if (r != MOVE_OK) { LOG("main", "center: goto: %s", move_result_str(r)); return r; }
    } else {
        r = search_goto(ax, ay - CENTER_STAGE_MM, false);   /* 2026-12-19 (Felix): drive forward with the object, no reversing */
        if (r != MOVE_OK) { LOG("main", "center: goto staging point: %s", move_result_str(r)); return r; }
        r = move_turn_to(90.0, TURN_MAX_SPEED);
        if (r != MOVE_OK) return r;
        position_get(&p);
        r = move_straight(ay - p.y, CENTER_APPROACH_SPEED);
    }
    if (r == MOVE_OK) {
        position_get(&p);
        r = move_turn_to(RAD2DEG(atan2(cy - p.y, cx - p.x)), TURN_MAX_SPEED / 2);   /* front toward the circle centre */
    }
    if (r == MOVE_OK) {
        position_get(&p);
        double px = p.x + GRAB_REACH_MM * cos(DEG2RAD(p.theta)), py = p.y + GRAB_REACH_MM * sin(DEG2RAD(p.theta));
        print_pose("center spot");
        if (gripper_release() != 0) LOG("main", "center: WARNING release failed (claws may still hold the object)");   /* 2026-12-22: part of the way, opens on while backing off */
        sleep_ms(CENTER_RELEASE_WAIT_MS);   /* 2026-12-13: wait until the claws are really open and the object is settled, then reverse */
        LOG("main", "center: object placed at about (%.0f, %.0f), %.0f mm from where it should be (%.0f, %.0f)", px, py, hypot(px - cx, py - cy), cx, cy);
    } else {
        LOG("main", "center: %s, object NOT placed", move_result_str(r));
    }
    move_result_t b = move_straight(-PLACE_BACKOFF_MM, DRIVE_EMPTY_SPEED);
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
static int front_grab(void)
{
    claws_for_looking();                   /* GRIP_LOOK_CLOSED: 0 = open the claws fully first, then measure; 1 = measure with the claws at the rest position */
    if (GRIP_LOOK_CLOSED && gripper_open() != 0) LOG("main", "front: WARNING gripper_open failed");
    print_pose("front start");
    bool found = false;
    move_result_t r = approach_confirm(FRONT_SEARCH_MAX_MM, &found);   /* 2026-12-19: shared with search_approach (search.c) */
    if (r != MOVE_OK) { LOG("main", "front: drive %s", move_result_str(r)); return -1; }
    if (!found) {
        LOG("main", "front: no object confirmed after driving %.0f mm -> stop", FRONT_SEARCH_MAX_MM);
        return -1;
    }
    print_pose("front at grab");
    int g = grab_verified();
    LOG("main", "front: %s", g == 0 ? "GRABBED" : "missed");
    return g;
}

/* Test command frontcenter: grab the object right in front → place it in the centre circle. The robot must be placed at the start position (START_X/Y in config.h) so the program knows where it is */
static void front_center_test(void)
{
    if (front_grab() != 0) return;
    move_result_t r = place_center(-1);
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
        /* 2026-12-19 (Felix): with the 17 cm ultrasonic range, search along lanes parallel to the side walls: SEARCH_LANES lanes from the
         * wall lane (closest to the wall the robot can still turn) through the middle to the other wall lane, a stop every SEARCH_LANE_STEP_MM.
         * Snake order: up one lane, down the next. From a wall lane the robot sees objects 10 cm from the wall diagonally (not straight on: too close) */
        int nx = SEARCH_LANES, ny = (int)ceil((ymax - ymin) / SEARCH_LANE_STEP_MM) + 1;
        int k = (ff_obs_idx - n1) % (nx * ny), col = k / ny, row = k % ny;
        if (col % 2) row = ny - 1 - row;
        *x = FX(xmin + (xmax - xmin) * (nx > 1 ? (double)col / (nx - 1) : 0.5));
        *y = ymin + (ymax - ymin) * (ny > 1 ? (double)row / (ny - 1) : 0.5);
    }
    *x = clampd(*x, xmin, xmax);
    *y = clampd(*y, ymin, ymax);
    ff_obs_idx++;
}

/* 2026-12-20 (Felix): correct the position during the game, so the errors do not pile up.
 * At an observation point where a wall is within the ultrasonic's 17 cm range along an axis (wall lanes, points near the back line),
 * face that wall and measure it. The floor echo can give a believable but wrong reading, so every measurement is confirmed the same way
 * as an object: back off RECAL_BACK_MM, measure again; only if the reading grew by that much is it the wall. Corrects x (side walls) or y (back wall). */
static void ff_recalibrate(void)
{
    if (!INGAME_RECAL) return;
    static const double dirs[3] = { 180.0, 0.0, -90.0 };   /* west wall, east wall, back wall; 90° = the midline, no wall there */
    for (int i = 0; i < 3 && system_running() && !game_is_over(); i++) {
        pose_t p;
        position_get(&p);
        const double d = dirs[i];
        const double expect = d == 180.0 ? p.x - US_OFFSET_MM : d == 0.0 ? FIELD_WIDTH_MM - p.x - US_OFFSET_MM : p.y - US_OFFSET_MM;
        if (expect < RECAL_MIN_MM || expect > RECAL_MAX_MM) continue;
        if (move_turn_to(d, TURN_MAX_SPEED) != MOVE_OK) return;
        int d1 = gripper_us_median();
        if (move_straight(-RECAL_BACK_MM, DRIVE_EMPTY_SPEED) != MOVE_OK) return;
        int d2 = gripper_us_median();
        if (d1 < 0 || d2 < 0 || fabs((d2 - d1) - RECAL_BACK_MM) > RECAL_TOL_MM) {
            LOG("recal", "facing %.0f deg: %d -> %d mm after backing %.0f mm: not the wall (floor echo?), no correction", d, d1, d2, RECAL_BACK_MM);
            continue;
        }
        position_get(&p);
        const char axis = d == -90.0 ? 'y' : 'x';
        const double value = d == 180.0 ? d2 + US_OFFSET_MM : d == 0.0 ? FIELD_WIDTH_MM - d2 - US_OFFSET_MM : d2 + US_OFFSET_MM;
        const double old = axis == 'x' ? p.x : p.y;
        if (fabs(value - old) > RECAL_GATE_MM) {
            LOG("recal", "facing %.0f deg: %c would jump %.0f -> %.0f mm, too big, ignored", d, axis, old, value);
            continue;
        }
        position_correct_axis(axis, value, 1.0);
        LOG("recal", "facing %.0f deg: wall at %d mm -> %c corrected %.0f -> %.0f mm (%+.0f)", d, d2, axis, old, value, value - old);
    }
}

/* 找一個物體：0 = 找到（*out）；-1 = 時間到 / 結束。比賽和測試指令都呼叫這個 */
static int g_find_stop_left_ms;     /* 2026-12-22: >0 = stop scanning (return -2) when fewer ms are left: the blind round needs them */
static int find_object(search_target_t *out)
{
#if !USE_FRONT_FIRST
    return search_find(out);
#else
    while (ff_wait_safety()) {
        if (g_find_stop_left_ms > 0 && game_time_left_ms() < g_find_stop_left_ms) return -2;
        int r = ff_scan_here(out);
        if (r < 0) return -1;
        if (r > 0) return 0;
        ff_recalibrate();                   /* 2026-12-20: nothing here, use the stop to correct the position against a nearby wall */
        double gx, gy;
        ff_next_obs_point(&gx, &gy);
        LOG("find", "go to observation point (%.0f, %.0f)", gx, gy);
        move_result_t m = search_goto(gx, gy, false);
        if (m == MOVE_ABORT_GAMEOVER) return -1;
        if (m == MOVE_STALLED) move_back_off(100.0, DRIVE_EMPTY_SPEED);   /* 爪子頂到牆：先退開再試下一個點 */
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
            r = place_center(-1);
            if (r == MOVE_ABORT_GAMEOVER) break;
            if (r != MOVE_OK) { LOG("main", "center failed: %s, search again", move_result_str(r)); continue; }
            LOG("main", "center test done, %d s left", game_time_left_ms() / 1000);
            return;
        }
        double hd, ox, oy;
        r = place_object(true, &hd, &ox, &oy);
        if (r == MOVE_ABORT_GAMEOVER) break;
        if (r != MOVE_OK) { LOG("main", "place failed: %s, search again", move_result_str(r)); continue; }

        r = move_straight(-PLACE_BACKOFF_MM, DRIVE_EMPTY_SPEED);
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
    const double hx = FX(HOME_X_MM), hy = START_Y_HERE + (g_field_side == SIDE_LEFT ? 0.0 : HOME2_Y_ADD_MM);
    for (int attempt = 0; attempt < 3 && ff_wait_safety(); attempt++) {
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

/* 2026-12-21 (Felix): every test ends at the start position: go home, then reverse until the rear touches the side wall again */
static void test_go_home(void)
{
    if (game_is_over() || !system_running()) return;
    if (return_home() != 0) { LOG("main", "test end: could not get back to the start position"); return; }
    int rc = position_touch_wall(g_field_side == SIDE_LEFT ? WALL_WEST : WALL_EAST);
    LOG("main", "test end: back at the start position (%s)", rc == 0 ? "rear touches the wall" : "rear touch not pressed, check by hand");
}

/* 2026-12-21 (Felix): drive to one of the known starting spots P1..P5 (field 2: Q1..Q5) and grab the object there.
 * Same method as front_grab: drive toward it, accept it only when the ultrasonic reading drops with the distance driven.
 * MOVE_OK = object in the claws, MOVE_ERROR = nothing there, anything else = could not get there */
typedef struct { int nr; double heading, standoff, extra, shift; } spot_t;
static const spot_t spot_plan[] = SPOT_PLAN;
#define N_SPOTS ((int)(sizeof spot_plan / sizeof spot_plan[0]))

static const char *g_spots;      /* option -p 24: only visit these spots (tests with fewer objects); NULL = all */
static bool spot_wanted(int nr) { return !g_spots || strchr(g_spots, '0' + nr); }

/* how far the robot can drive straight on from here (heading th) before an open claw comes too close to a fence */
static double g_claw_margin = SPOT_AROUND_FENCE_MM;   /* 2026-12-22: smaller for the last straight into the corner */
static double claw_room(const pose_t *p, double th, double want)
{
    const double c = cos(DEG2RAD(th)), s = sin(DEG2RAD(th)), m = g_claw_margin;
    double d = 0;
    for (; d < want; d += 5.0)
        for (int side = -1; side <= 1; side += 2) {
            const double x = p->x + (d + 5.0 + ROBOT_FRONT_MM) * c - side * ROBOT_HALF_WIDTH_MM * s;
            const double y = p->y + (d + 5.0 + ROBOT_FRONT_MM) * s + side * ROBOT_HALF_WIDTH_MM * c;
            if (x < m || x > FIELD_WIDTH_MM - m || y < m) return d;
            if (y < CORNER_R_MM && (x < CORNER_R_MM || x > FIELD_WIDTH_MM - CORNER_R_MM) &&
                hypot(x - (x < CORNER_R_MM ? CORNER_R_MM : FIELD_WIDTH_MM - CORNER_R_MM), y - CORNER_R_MM) > CORNER_R_MM - m) return d;   /* round corner piece */
        }
    return want;
}

/* 2026-12-22 (Felix): corner spot. Go to the curve start, turn to CURVE_H0, drive the curve to CURVE_H1, then straight with the sensor (mode 0) or
 * blind (mode 2), close the claws, and come out the same way reversing. All numbers in Robot 1 coordinates, FX / FTH mirror them for field 2 */
static bool g_corner_short = true;     /* 2026-12-22: P2's object is gone, the corner spot may be approached along the short fence */
static move_result_t grab_curve(const spot_t *sp, int mode)
{
    if (mode == 1) { LOG("spot", "%d: corner spot, no search around it (the blind grab comes later)", sp->nr); return MOVE_ERROR; }
    static const double pos[][2] = SEARCH_PRIOR_OBJECTS;
    const bool sh = g_corner_short;
    const double ox = pos[sp->nr - 1][0] + (sh ? CURVE_DX_MM : CURVE_LONG_DX_MM), oy = pos[sp->nr - 1][1] + (sh ? CURVE_DY_MM : CURVE_LONG_DY_MM);
    const double h0 = sh ? CURVE_H0_DEG : CURVE_LONG_H0_DEG, h1 = sh ? CURVE_H1_DEG : CURVE_LONG_H1_DEG, ux = cos(DEG2RAD(h1)), uy = sin(DEG2RAD(h1));
    const double lx = ox - (GRAB_REACH_MM + CURVE_LOOK_MM) * ux, ly = oy - (GRAB_REACH_MM + CURVE_LOOK_MM) * uy;   /* axle at the end of the curve */
    const double la = (sh ? CURVE_SHORT_R_MM : CURVE_R_MM) * DEG2RAD(fabs(h1 - h0));
    double sx = lx, sy = ly;            /* curve start: walk the curve backward from its end */
    for (int i = 0; i < 60; i++) {
        const double t = DEG2RAD(h1 + (h0 - h1) * (i + 0.5) / 60.0);
        sx -= la / 60.0 * cos(t);
        sy -= la / 60.0 * sin(t);
    }
    const double dturn = wrap_deg(FTH(h1) - FTH(h0));
    LOG("spot", "%c%d (corner, along the %s fence) at (%.0f, %.0f): curve from (%.0f, %.0f) heading %.0f, %.0f mm, turn %+.0f deg, %s, %d s left", g_field_side == SIDE_LEFT ? 'P' : 'Q',
        sp->nr, sh ? "short" : "long", FX(ox), oy, FX(sx), sy, FTH(h0), la, dturn, mode == 2 ? "BLIND" : "looking", game_time_left_ms() / 1000);
    gripper_move_empty(true);   /* 2026-12-22: the claws open while the robot drives there */
    move_set_hold_speed(strchr(SPOT_CYLINDERS, '0' + sp->nr) ? HOLD_MAX_SPEED : HOLD_CUBE_MAX_SPEED);
    move_result_t r = search_goto(FX(sx), sy, false);
    if (r == MOVE_STALLED) { move_back_off(100.0, DRIVE_EMPTY_SPEED); r = search_goto(FX(sx), sy, false); }
    if (r != MOVE_OK) { LOG("spot", "cannot get there: %s", move_result_str(r)); return r == MOVE_ERROR ? MOVE_STALLED : r; }
    if ((r = move_turn_to(FTH(h0), TURN_MAX_SPEED)) != MOVE_OK) return r;
    const curve_seg_t in = { la, dturn }, out = { la, -dturn };
    if ((r = move_curve(&in, 1, CURVE_SPEED, 0.0, CURVE_SPEED)) != MOVE_OK) { LOG("spot", "curve: %s", move_result_str(r)); return r; }
    {   /* 2026-12-22: on field 2 the curve turned only 26 of 30 deg, the straight then went toward the back wall (left claw rubbed it).
         * Felix: no extra turn once parallel: correct only a clear error */
        pose_t q;
        position_get(&q);
        if (fabs(wrap_deg(FTH(h1) - q.theta)) > CURVE_END_TOL_DEG) move_turn_fine(FTH(h1));
    }
    pose_t a, b;
    position_get(&a);
    print_pose("curve end");
    bool found = false;
    gripper_wait_empty();
    /* 2026-12-22: field 2 stopped 2.5 cm short of the cube (the claw tip came within 12 mm of the back wall by the calculated pose), Felix: 1.5 cm further */
    g_claw_margin = CORNER_FENCE_MM;
    if (mode == 2) {
        const double want = CURVE_LOOK_MM + BLIND_EXTRA_MM, go = claw_room(&a, FTH(h1), want);
        if (go < want - 1.0) LOG("spot", "%d blind: a fence limits the way to %.0f of %.0f mm", sp->nr, go, want);
        r = move_straight(go, SEARCH_APPROACH_SPEED);
        found = r == MOVE_OK;
    } else {
        const double want = CURVE_LOOK_MM + sp->extra, go = claw_room(&a, FTH(h1), want);
        if (go < want - 1.0) LOG("spot", "%d: a fence limits the way to %.0f of %.0f mm", sp->nr, go, want);
        r = approach_confirm(go, &found);
    }
    g_claw_margin = SPOT_AROUND_FENCE_MM;
    if (r != MOVE_OK) return r;
    if (!found && mode == 0) {
        /* 2026-12-22 (Felix): not seen: do not back out and come again later, the claws are already at the grab point: grab blind now */
        LOG("spot", "%d not seen: grab BLIND here", sp->nr);
        mode = 2;
        found = true;
    }
    position_get(&b);
    if (found) {
        print_pose("spot at grab");
        search_forget(FX(ox), oy);
        if (grab_verified() != 0) return MOVE_ERROR;
        LOG("spot", "%d %s, %d s left", sp->nr, mode == 2 ? "grabbed blind (maybe nothing in the claws)" : "GRABBED", game_time_left_ms() / 1000);
    } else {
        LOG("spot", "%d not seen, back out", sp->nr);
    }
    const int sp_out = found ? move_hold_speed() : CURVE_SPEED;
    if ((r = move_straight(-hypot(b.x - a.x, b.y - a.y), sp_out)) != MOVE_OK) return r;
    if ((r = move_curve_back(&out, 1, sp_out)) != MOVE_OK) { LOG("spot", "curve back: %s", move_result_str(r)); return r; }
    print_pose("corner out");
    if (!found) search_forget(FX(ox), oy);
    return found ? MOVE_OK : MOVE_ERROR;
}

/* mode 0: first visit, the object should stand exactly on the spot. 1: second visit, look around the spot.
 * 2 (2026-12-22, Felix): last chance, nothing was found anywhere: take the object as standing on its spot and grab it BLIND */
static move_result_t grab_at_spot(const spot_t *sp, int mode)
{
    const bool around = mode == 1;
    if (sp->nr == SPOT_CURVE_NR) return grab_curve(sp, mode);
    static const double pos[][2] = SEARCH_PRIOR_OBJECTS;
    const double ox = FX(pos[sp->nr - 1][0] + sp->shift), oy = pos[sp->nr - 1][1];   /* where to drive at (the spot, or beside it) */
    pose_t p;
    position_get(&p);
    const bool direct = sp->heading > 900.0;
    const double hd = direct ? RAD2DEG(atan2(oy - p.y, ox - p.x)) : FTH(sp->heading);
    const double c = cos(DEG2RAD(hd)), s = sin(DEG2RAD(hd));
    const double sx = ox - sp->standoff * c, sy = oy - sp->standoff * s;
    LOG("spot", "%c%d at (%.0f, %.0f): go to (%.0f, %.0f), heading %.0f, %d s left", g_field_side == SIDE_LEFT ? 'P' : 'Q', sp->nr, ox, oy, sx, sy, hd,
        game_time_left_ms() / 1000);
    gripper_move_empty(true);   /* 2026-12-22: the claws open while the robot drives to the stand-off */
    move_set_hold_speed(strchr(SPOT_CYLINDERS, '0' + sp->nr) ? HOLD_MAX_SPEED : HOLD_CUBE_MAX_SPEED);
    move_result_t r = MOVE_OK;
    if (!direct || hypot(ox - p.x, oy - p.y) > sp->standoff + 20.0) r = search_goto(sx, sy, false);
    if (r == MOVE_STALLED) { move_back_off(100.0, DRIVE_EMPTY_SPEED); r = search_goto(sx, sy, false); }
    if (r != MOVE_OK) { LOG("spot", "cannot get there: %s", move_result_str(r)); return r == MOVE_ERROR ? MOVE_STALLED : r; }

    static const double aim_first[] = { 0.0, SPOT_AIM_DEG, -SPOT_AIM_DEG }, aim_around[] = SPOT_AROUND_DEG;
    const double *aim = around ? aim_around : aim_first;
    const int n_aim = mode == 2 ? 0 : around ? (int)(sizeof aim_around / sizeof aim_around[0]) : (int)(sizeof aim_first / sizeof aim_first[0]);
    gripper_wait_empty();
    for (int i = 0; i < n_aim; i++) {
        position_get(&p);
        const double dir = RAD2DEG(atan2(oy - p.y, ox - p.x)) + aim[i];
        const double dist = hypot(ox - p.x, oy - p.y);
        if ((r = move_turn_to(dir, TURN_MAX_SPEED)) != MOVE_OK) return r;
        bool found = false;
        pose_t a, b;
        position_get(&a);
        double reach = fmax(dist - GRAB_REACH_MM, 0.0) + (around ? SPOT_AROUND_EXTRA_MM : sp->extra);
        {   /* 2026-12-22: also in the first round (P5 is now driven at straight, an aim of +-10 deg would bring a claw to the fence) */
            reach = claw_room(&a, dir, reach);
            if (reach < FRONT_CONFIRM_MM + 20.0) { LOG("spot", "%d aim %+.0f deg: a fence is too close, skip", sp->nr, aim[i]); continue; }
        }
        r = approach_confirm(reach, &found);
        if (r != MOVE_OK) return r;
        if (found) {
            print_pose("spot at grab");
            search_forget(ox, oy);
            if (grab_verified() != 0) return MOVE_ERROR;
            LOG("spot", "%d GRABBED, %d s left", sp->nr, game_time_left_ms() / 1000);
            if (!direct && sp->heading != 0.0) move_straight(-SPOT_WALL_BACKOFF_MM, DRIVE_MAX_SPEED);   /* next to a fence: room to turn */
            return MOVE_OK;
        }
        position_get(&b);
        LOG("spot", "%d not seen (aim %+.0f deg), back off", sp->nr, aim[i]);
        if ((r = move_straight(-hypot(b.x - a.x, b.y - a.y), DRIVE_EMPTY_SPEED)) != MOVE_OK) return r;
    }
    if (mode == 2) {
        /* 2026-12-22 (Felix): not found at the spot, around it, nor by the scan: drive to the grab point and close the claws */
        position_get(&p);
        const double dir = RAD2DEG(atan2(oy - p.y, ox - p.x)), dist = hypot(ox - p.x, oy - p.y);
        LOG("spot", "%d: not seen, grab BLIND at the spot (%.0f, %.0f)", sp->nr, ox, oy);
        if ((r = move_turn_to(dir, TURN_MAX_SPEED)) != MOVE_OK) return r;
        position_get(&p);
        const double want = fmax(dist - GRAB_REACH_MM, 0.0) + BLIND_EXTRA_MM, go = claw_room(&p, dir, want);
        if (go < want - 1.0) LOG("spot", "%d blind: a fence limits the way to %.0f of %.0f mm", sp->nr, go, want);
        if ((r = move_straight(go, SEARCH_APPROACH_SPEED)) != MOVE_OK) return r;
        search_forget(ox, oy);
        if (grab_verified() != 0) return MOVE_ERROR;
        LOG("spot", "%d grabbed blind (maybe nothing in the claws), %d s left", sp->nr, game_time_left_ms() / 1000);
        if (!direct && sp->heading != 0.0) move_straight(-SPOT_WALL_BACKOFF_MM, DRIVE_MAX_SPEED);
        return MOVE_OK;
    }
    LOG("spot", "%d: no object %s, go on with the next one", sp->nr, around ? "around it" : "there");
    search_forget(ox, oy);
    return MOVE_ERROR;
}

static bool is_cylinder(int nr) { return strchr(SPOT_CYLINDERS, '0' + nr) != NULL; }

static void strategy_run(void)
{
    print_pose("start");
    g_in_game = true;
    /* At the start the front faces 0° (toward the middle of the field), and the rear is only a few cm from the side wall of the start area:
     * START_WALL_ALIGN = 1: reverse straight into the side wall to correct x and heading, no turning needed, and it doesn't pass the back row of objects.
     * Either way, it then drives ~5 cm forward away from the wall and stops at x ≈ 170. */
    start_from_wall();

    int shots = 0, next_spot = 0;
    /* 2026-12-21 (Felix): round 1 = all spots, round 2 = look around the spots whose object was not placed, after that = scan for the rest */
    int round = 1, placed = 0, total = 0, cur = -1;
    bool spot_done[N_SPOTS] = { false };
    for (int i = 0; i < N_SPOTS; i++) total += spot_wanted(spot_plan[i].nr);
    if (!g_spots) total = OBJECTS_TOTAL;
    static const double spot_pos[][2] = SEARCH_PRIOR_OBJECTS;
    for (int i = 0; i < N_SPOTS; i++)       /* test with -p: nothing stands on the other spots, do not drive around them */
        if (!spot_wanted(spot_plan[i].nr)) search_forget(FX(spot_pos[spot_plan[i].nr - 1][0]), spot_pos[spot_plan[i].nr - 1][1]);
    /* time the blind round needs for all objects still missing */
#define BLIND_NEED_MS() ({ int n_ = 0; for (int i_ = 0; i_ < N_SPOTS; i_++) if (spot_wanted(spot_plan[i_].nr) && !spot_done[i_]) n_ += is_cylinder(spot_plan[i_].nr) ? SPOT_MIN_TIME_CENTER_MS : SPOT_MIN_TIME_MS; n_; })
    int scan_until = -1;
    bool recal_done = false;
    int in_circle = 0;          /* 2026-12-21 (Felix): cylinders (P3, P4) go to the centre circle, cubes (P1, P2, P5) are struck. Was: the first object to the circle */
    while (!game_is_over() && system_running()) {
        if (game_time_left_ms() < RETURN_RESERVE_MS) { LOG("main", "only %d s left: stop looking for objects, go home", game_time_left_ms() / 1000); break; }
        if (placed >= total) { LOG("main", "all %d objects placed, go home", total); break; }
        /* 2026-12-22 (Felix): round 1 = the spots, 2 = around the missing spots, 3 = scan the field (not in -p tests), 4 = grab BLIND at the missing
         * spots. The scan stops early when the time left is only enough for the blind grabs */
        if (next_spot >= N_SPOTS && round != 3) {
            if (round == 4) { LOG("main", "blind round over: %d of %d objects placed", placed, total); break; }
            LOG("main", "round %d over: %d of %d objects placed, %d missing, %d s left", round, placed, total, total - placed, game_time_left_ms() / 1000);
            for (int i = 0; i < N_SPOTS; i++)
                if (spot_wanted(spot_plan[i].nr) && !spot_done[i]) LOG("main", "  missing: object of spot %d", spot_plan[i].nr);
            round++;
            if (round == 3 && g_spots) round = 4;
            next_spot = round == 3 ? N_SPOTS : 0;
            if (round == 3) LOG("main", "scan the field, stop at %d s left for the blind grabs", BLIND_NEED_MS() / 1000);
            if (round == 4) LOG("main", "nothing found: grab BLIND at the missing spots");
        }
        cur = -1;
        bool scan_obj = false;
        if (next_spot < N_SPOTS) {
            /* 2026-12-21 (Felix): first the known starting spots, one after the other */
            const spot_t *sp = &spot_plan[next_spot++];
            cur = next_spot - 1;
            if (!spot_wanted(sp->nr) || spot_done[cur]) continue;
            /* not enough time for a strike may still be enough for a cylinder, so look at the next spot too */
            if (game_time_left_ms() < (is_cylinder(sp->nr) ? SPOT_MIN_TIME_CENTER_MS : SPOT_MIN_TIME_MS)) {
                LOG("main", "only %d s left, not enough for the object of spot %d", game_time_left_ms() / 1000, sp->nr);
                continue;
            }
            for (int i = 0; i < N_SPOTS; i++)
                if (spot_plan[i].nr == 2) g_corner_short = !spot_wanted(2) || spot_done[i];
            move_result_t gr = grab_at_spot(sp, round == 4 ? 2 : round == 2 ? 1 : 0);
            if (gr == MOVE_ABORT_GAMEOVER) break;
            if (gr == MOVE_ABORT_SAFETY) ff_wait_safety();
            if (gr != MOVE_OK) continue;
        } else if (g_spots) {
            break;                          /* test with -p: only these spots, then go home */
        } else {
        /* all spots visited: look for objects that moved or came from the opponent */
        if (game_time_left_ms() < BLIND_NEED_MS()) {
            LOG("main", "%d s left: stop scanning, grab BLIND at the missing spots", game_time_left_ms() / 1000);
            round = 4; next_spot = 0;
            continue;
        }
        claws_for_looking();                /* 2026-12-13: the sensor can only see ahead with the claws at the rest position; search_approach opens them when close to the object */

        search_target_t t;
        if (scan_until < 0) scan_until = (int)fmax(game_time_left_ms() - SCAN_MAX_MS, 0);   /* time left when the scan must end */
        g_find_stop_left_ms = (int)fmax(BLIND_NEED_MS(), scan_until);
        const int fr = find_object(&t);
        g_find_stop_left_ms = 0;
        if (fr == -2) { round = 4; next_spot = 0; LOG("main", "%d s left: stop scanning, grab BLIND at the missing spots", game_time_left_ms() / 1000); continue; }
        if (fr != 0) break;                 /* time is up */
        move_set_hold_speed(HOLD_MAX_SPEED);   /* found by the scan: goes to the circle, carried like a cylinder */
        LOG("main", "target at (%.0f, %.0f), %d s left", t.x, t.y, game_time_left_ms() / 1000);

        move_result_t r = search_approach(&t);
        if (r == MOVE_ABORT_GAMEOVER) break;
        if (r != MOVE_OK) { LOG("main", "approach: %s, search again", move_result_str(r)); continue; }

        if (grab_verified() != 0) {
            LOG("main", "missed at (%.0f, %.0f), search again", t.x, t.y);
            ff_mark_failed(&t);
            continue;
        }
        /* cube or cylinder? The sensor cannot tell: take it for the missing object whose spot is nearest */
        double best = 1e9;
        for (int i = 0; i < N_SPOTS; i++) {
            const double *q = spot_pos[spot_plan[i].nr - 1];
            const double d = hypot(FX(q[0]) - t.x, q[1] - t.y);
            if (!spot_done[i] && d < best) { best = d; cur = i; }
        }
        if (cur >= 0) LOG("main", "taken for the missing object of spot %d; found by the scan: into the circle whatever it is", spot_plan[cur].nr);
        scan_obj = true;    /* 2026-12-22 (Felix): at the end of the match, cube or cylinder, it goes to the centre circle */
        }
        if (scan_obj || (cur >= 0 && is_cylinder(spot_plan[cur].nr))) {
            move_result_t cr = place_center(in_circle);
            if (cr != MOVE_OK && cr != MOVE_ABORT_GAMEOVER && gripper_is_closed()) {
                LOG("main", "center failed (%s) with the object still held, try once more", move_result_str(cr));
                cr = place_center(in_circle);
            }
            if (cr != MOVE_OK && cr != MOVE_ABORT_GAMEOVER && gripper_is_closed()) give_up_object();
            if (cr == MOVE_ABORT_GAMEOVER) break;
            if (cr != MOVE_OK) { LOG("main", "center failed: %s, search again", move_result_str(cr)); continue; }
            in_circle++;
            placed++;
            if (cur >= 0) spot_done[cur] = true;
            LOG("main", "cylinder #%d is in the circle, %d of %d objects placed, %d s left", in_circle, placed, total, game_time_left_ms() / 1000);
            continue;
        }
        move_result_t sr = place_and_strike(true);
        if (sr != MOVE_OK && sr != MOVE_ABORT_GAMEOVER && gripper_is_closed()) {
            LOG("main", "place/strike failed (%s) with the object still held, try once more", move_result_str(sr));
            sr = place_and_strike(true);
        }
        if (sr != MOVE_OK && sr != MOVE_ABORT_GAMEOVER && gripper_is_closed()) give_up_object();
        if (sr == MOVE_ABORT_GAMEOVER) break;
        if (sr != MOVE_OK) { LOG("main", "place/strike failed: %s, search again", move_result_str(sr)); continue; }
        shots++;
        g_shot_nr = shots;
        placed++;
        if (cur >= 0) spot_done[cur] = true;
        LOG("main", "shot #%d done, %d scans so far, %d of %d objects placed", shots, search_scan_count(), placed, total);
        /* 2026-12-22 (Felix): touch a wall once, around half time, where the route is next to it anyway: right after a strike the robot stands
         * about 27 cm from our side wall facing the midline; turn to face the field (the next spot is that way), reverse into the side wall: x and heading
         * corrected for a few seconds. Was: after the 2nd strike, back wall + side wall, about 19 s */
        if (!recal_done && placed < total && game_time_left_ms() <= GAME_DURATION_S * 1000 - RECAL_MID_AFTER_MS && game_time_left_ms() > SPOT_MIN_TIME_CENTER_MS) {
            recal_done = true;
            recal_x_at_side_wall();
        }
    }
    LOG("main", "game over: %d shots, %d scans", shots, search_scan_count());
    test_go_home();   /* back to the start position, rear against the side wall */
}

/* ------------------------------------------------------------------ */

static void usage(const char *prog)
{
    printf("usage: %s [-s 1|2] [-w 0|1] [-t sec] [-d sec] [-n] [-y] <command> [arg] [arg2]\n"
           "  -s 1|2   field 1 = midline on the robot's left at the start (= L), field 2 = midline on the robot's right (= R)\n"
           "  -a 8     TEST ONLY: strike turned this many degrees to the right (0..20, default: config.h)\n"
           "  -o 30    TEST ONLY: when struck the object is this many mm further from the wheel than the club centre (default: config.h)\n"
           "  -p 24    TEST ONLY: visit only the object spots P2 and P4 (default all five), then go home\n"
           "           (L|R also accepted; default: config.h)\n"
           "  -t sec   game duration (default %d)\n"
           "  -w 0|1   wall strike (left side only): 1 = put the object by the left wall before the midline and strike it parallel to the wall,\n"
           "           0 = old drop spot + aim (default per field: STRIKE_WALL_FIELD1 / STRIKE_WALL_FIELD2 in config.h)\n"
           "  -n       disable midline safety (bench tests only!)\n"
           "  -y       don't wait for ENTER before starting\n"
           "  -d sec   start after a countdown of sec seconds, no keyboard needed (default 10 s when there is no terminal)\n"
           "commands:\n"
           "  run              full game (default); at the end it drives back to the start area\n"
           "  spot [n]         drive to the object spot Pn / Qn (1..5, default all), grab it, put it down, go home\n"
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
           "  strike [1]       grab the object in front (like front), then place + side-step + fire; 1 = first drive to the drop spot by the side wall like in the game\n"
           "                   strike 1|2|3 [pct]: like the 1st / 2nd / 3rd cube of a game (its own lane), pct = power for this test only\n"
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
    while ((opt = getopt(argc, argv, "s:t:d:w:p:o:a:nyh")) != -1) {
        switch (opt) {
        case 's':
            /* 2026-12-19 (Felix's names): field 1 = midline on the robot's LEFT at the start = SIDE_LEFT;
             *                          field 2 = midline on the robot's RIGHT at the start = SIDE_RIGHT */
            if (optarg[0] == 'L' || optarg[0] == 'l' || optarg[0] == '1')      g_field_side = SIDE_LEFT;
            else if (optarg[0] == 'R' || optarg[0] == 'r' || optarg[0] == '2') g_field_side = SIDE_RIGHT;
            else { usage(argv[0]); return 1; }
            break;
        case 't': duration = atoi(optarg); break;
        case 'p': g_spots = optarg; break;
        case 'a': g_right_deg = clampd(atof(optarg), 0.0, 20.0); break;
        case 'o': g_lane_out = clampd(atof(optarg), -10.0, 45.0); break;
        case 'w': g_wall_strike = atoi(optarg) != 0; break;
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
    /* 2026-12-20: the robot must stay fully autonomous during the game. If the WiFi / ssh connection drops, the program would get
     * SIGHUP (and SIGPIPE/EIO when printing) and die with the motors still running. Ignore both: the game goes on without the laptop */
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);

    LOG("main", "backend: %s, command: %s", hal_backend_name(), cmd);
    LOG("main", "field side: %s = field %d (midline on the robot's %s at the start)", field_side_str(),
        g_field_side == SIDE_LEFT ? 1 : 2, g_field_side == SIDE_LEFT ? "left" : "right");
    if (g_wall_strike < 0) g_wall_strike = g_field_side == SIDE_LEFT ? STRIKE_WALL_FIELD1 : STRIKE_WALL_FIELD2;
    LOG("main", "strike mode: %s", g_wall_strike ? (g_field_side == SIDE_LEFT ? "smooth push, strike parallel to the west wall" : "smooth push, strike diagonally at the opponent start area") : "old drop spot + aim (-w 0)");
    if (hal_init() != 0) return 1;

    /* start while the robot is still: the gyro calibration is in sensors_start */
    if (sensors_start() != 0) { hal_shutdown(); return 1; }
    position_start(FX(START_X_MM), START_Y_HERE, FTH(START_THETA_DEG));

    bool need_grip   = !strcmp(cmd, "run") || !strcmp(cmd, "grip") || !strcmp(cmd, "search") ||
                       !strcmp(cmd, "strike") || !strcmp(cmd, "place") || !strcmp(cmd, "center") ||
                       !strcmp(cmd, "front") || !strcmp(cmd, "frontcenter") ||
                       !strcmp(cmd, "test4") || !strcmp(cmd, "test5") || !strcmp(cmd, "spot");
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
    } else if (!strcmp(cmd, "spot")) {
        /* ./robot spot 3 = only fetch the object at P3 (Q3), put it down again and go home; ./robot spot = all five, one after the other */
        start_from_wall();
        for (int i = 0; i < N_SPOTS && system_running() && !game_is_over(); i++) {
            if ((arg > 0 && spot_plan[i].nr != (int)arg) || !spot_wanted(spot_plan[i].nr)) continue;
            move_result_t r = grab_at_spot(&spot_plan[i], false);
            LOG("main", "spot %d -> %s", spot_plan[i].nr, r == MOVE_OK ? "GRABBED" : move_result_str(r));
            if (r == MOVE_OK) { gripper_open(); move_back_off(FRONT_BACKOFF_MM, DRIVE_EMPTY_SPEED); }
        }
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
        /* 2026-12-21 (Felix: test the strike alone): strike 1 / 2 / 3 = like the 1st / 2nd / 3rd cube of a game (its own lane), second number = power */
        if (arg >= 1 && arg <= 3) g_shot_nr = (int)arg - 1;
        g_power = clampi((int)arg2, 0, 100);
        /* 2026-12-19: grab with front_grab (ultrasonic, stops at the object) instead of a blind 300 mm drive + grab, which knocked the object over */
        if (front_grab() != 0) {
            LOG("main", "strike: no object grabbed -> stop");
        } else {
            /* strike 1 = first drive to the drop spot by the left wall (PLACE_AXLE_X/Y), like in the game; strike / strike 0 = put it down right here */
            move_result_t r = place_and_strike(arg != 0);
            LOG("main", "strike -> %s", move_result_str(r));
        }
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
    if (need_grip && strcmp(cmd, "run") && strcmp(cmd, "grip")) test_go_home();   /* strategy_run goes home by itself */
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