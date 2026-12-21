/*
 * search.c — find the game objects with the ultrasonic sensor
 *
 * ===== Why not "turn once every 10 cm of movement" =====
 *   One turn takes about 8.5 s (faster and the ultrasonic misses small things). Our half is 120 x 100 cm; one point every 10 cm would mean dozens of points,
 *   too many for 3 minutes. The ultrasonic sees a 4 cm high object within about 50–80 cm, so observation points 30 cm apart are enough
 *   (SEARCH_STEP_MM; to go back to 10 cm just change config.h).
 *   The real problem with a long robot is that "the claws sweep things when turning in place": the claw tip is about 25 cm from the axle, so one turn sweeps a circle
 *   of radius 25 cm. So observation points automatically stay at least that far from the walls and the middle line, and the phase 1 points are chosen
 *   ≥ 27 cm from the objects' starting positions. Also, while turning, stop as soon as a "very close object" is seen, instead of turning on and knocking it away.
 *
 * ===== How to tell objects from walls (1.5) =====
 *   We know our own position (x, y, θ) and the field size, so for every direction "the distance where the wall should be" can be computed:
 *     expected wall distance = distance from the ultrasonic position along this direction to the four walls of the field (ray cast).
 *     The ultrasonic beam is ±US_BEAM_HALF_DEG wide; when looking at a wall at an angle, the echo from the edge of the beam comes back first,
 *     so take the minimum over several directions inside the beam.
 *   A reading counts as "an object" only if all of these hold:
 *     1. reading < SEARCH_MAX_RANGE_MM (echoes from small things far away are unreliable)
 *     2. reading is at least SEARCH_WALL_MARGIN_MM closer than the expected wall distance (not the wall)
 *     3. the estimated object centre is in our half, more than SEARCH_EDGE_MARGIN_MM from the walls (not a strange corner echo),
 *        and far enough from the middle line that the front won't reach the stop line when grabbing
 *   Consecutive object readings are joined into one stretch (one missing reading in between is allowed; a jump of more than 10 cm in distance splits it), then:
 *     4. at least SEARCH_MIN_HITS readings (filters single noisy readings)
 *     5. width: even a very small thing is seen across the whole beam width (2 x 12°), so
 *        estimated width = distance x (stretch angle − 2 x beam half-angle). Anything wider than SEARCH_MAX_OBJ_WIDTH_MM is
 *        a big thing (the opponent robot), not a 5 cm game object.
 *   The bearing is the "middle angle" of the stretch, the distance is the stretch's minimum, plus the object radius 2.5 cm gives the centre.
 *   The ultrasonic's angle resolution is poor, so after finding it, drive to 35 cm and scan again ±25° to correct.
 */
#include "search.h"
#include <string.h>
#include "gripper.h"
#include "position.h"
#include "robot_state.h"
#include "safety.h"
#include "config.h"
#include "common.h"

#include <stdlib.h>

#define MAX_SAMPLES  600
#define MAX_CANDS    16
#define MAX_FAILED   16

typedef struct {
    double th;        /* front direction at the moment of the reading (deg) */
    double sx, sy;    /* position of the ultrasonic sensor */
    double d;         /* ultrasonic distance, < 0 invalid */
    bool   obj;       /* this reading looks like an object */
} sample_t;

static sample_t buf[MAX_SAMPLES];   /* only used by the main program thread */
static int      scans_done;
static int      p1_idx, p2_idx;
static struct { double x, y; int fails; } failed[MAX_FAILED];
static int      n_failed;
static bool     last_scan_complete;   /* whether the last scan turned all the way (was not interrupted by "seeing a very close object") */

/* remembered object positions: only used to drive around them, not to decide which one to grab */
#define MAX_KNOWN 16
static struct { double x, y; } known[MAX_KNOWN];
static int n_known = -1;              /* -1 = not initialised yet, filled with SEARCH_PRIOR_OBJECTS on first use */

int search_scan_count(void) { return scans_done; }

/* ---------------- Geometry ---------------- */

/* when turning once in place, how far the furthest point of the body is from the axle (front corner of the claws) */
static double sweep_radius(void) { return hypot(ROBOT_FRONT_MM, ROBOT_HALF_WIDTH_MM); }

/* area where turning once in place won't hit a wall and the front won't pass the stop line */
static double safe_xmin(void) { return sweep_radius() + 20.0; }
static double safe_xmax(void) { return FIELD_WIDTH_MM - sweep_radius() - 20.0; }
static double safe_ymin(void) { return sweep_radius() + 20.0; }
/* keep 40 mm extra from the middle line: goto can be 1–2 cm off, and odometry drifts while turning */
static double safe_ymax(void) { return MIDLINE_Y_MM - MIDLINE_STOP_MM - sweep_radius() - 40.0; }

/* while safety has taken over (backing off the middle line), wait until it gives control back, so a search attempt is not wasted */
static bool wait_safety(void)
{
    while (drive_override_active() && !game_is_over() && system_running()) sleep_ms(20);
    return !game_is_over() && system_running();
}

static bool safe_spot(double x, double y)
{
    return x >= safe_xmin() - 1 && x <= safe_xmax() + 1 && y >= safe_ymin() - 1 && y <= safe_ymax() + 1;
}

/* how close the object centre may be to the middle line: when grabbing the axle is GRAB_REACH in front of the object, and the front must not pass the stop line */
static double max_obj_y(void)
{
    return MIDLINE_Y_MM - MIDLINE_STOP_MM - (ROBOT_FRONT_MM - GRAB_REACH_MM) - 10.0;
}

/* distance from (sx, sy) along direction th to the field boundary. There is no wall at the middle line, so in the y direction the ray goes to the far back line */
static double raycast_wall(double sx, double sy, double th_deg)
{
    double c = cos(DEG2RAD(th_deg)), s = sin(DEG2RAD(th_deg)), best = 1e9;
    if (c > 1e-6)  best = fmin(best, (FIELD_WIDTH_MM - sx) / c);
    if (c < -1e-6) best = fmin(best, -sx / c);
    if (s > 1e-6)  best = fmin(best, (FIELD_LENGTH_MM - sy) / s);
    if (s < -1e-6) best = fmin(best, -sy / s);
    return best;
}

/* nearest wall inside the beam */
static double expected_wall(double sx, double sy, double th_deg)
{
    double m = 1e9;
    for (double a = -US_BEAM_HALF_DEG; a <= US_BEAM_HALF_DEG + 1e-9; a += 2.0)
        m = fmin(m, raycast_wall(sx, sy, th_deg + a));
    return m;
}

static bool in_object_area(double ox, double oy)
{
    return ox > SEARCH_EDGE_MARGIN_MM && ox < FIELD_WIDTH_MM - SEARCH_EDGE_MARGIN_MM &&
           oy > SEARCH_EDGE_MARGIN_MM && oy < max_obj_y();
}

static bool is_failed_spot(double x, double y)
{
    for (int i = 0; i < n_failed; i++)
        if (failed[i].fails >= 2 && hypot(x - failed[i].x, y - failed[i].y) < SEARCH_FAIL_RADIUS_MM) return true;
    return false;
}

/* 1.5: is this reading an object or a wall */
static bool classify(const sample_t *p)
{
    if (p->d < 0 || p->d > SEARCH_MAX_RANGE_MM) return false;
    /* 2026-12-13: the real ultrasonic often gives a fixed false reading of 326 (at object edges, or a flat face pressed against it), which would be taken as a fake object → not used */
    if (p->d >= SEARCH_US_GHOST_LO_MM && p->d <= SEARCH_US_GHOST_HI_MM) return false;
    if (p->d > expected_wall(p->sx, p->sy, p->th) - SEARCH_WALL_MARGIN_MM) return false;   /* it is the wall */
    double ox = p->sx + (p->d + OBJ_RADIUS_MM) * cos(DEG2RAD(p->th));
    double oy = p->sy + (p->d + OBJ_RADIUS_MM) * sin(DEG2RAD(p->th));
    return in_object_area(ox, oy);
}

/* ---------------- Remembering objects, detours ---------------- */

static void known_init(void)
{
    if (n_known >= 0) return;
    static const double pri[][2] = SEARCH_PRIOR_OBJECTS;
    n_known = 0;
    for (size_t i = 0; i < sizeof pri / sizeof pri[0] && n_known < MAX_KNOWN; i++) {
        known[n_known].x = FX(pri[i][0]);
        known[n_known].y = pri[i][1];
        n_known++;
    }
}

static void known_remove(int i) { known[i] = known[--n_known]; }

static void known_forget_near(double x, double y, double r)
{
    known_init();
    for (int i = n_known - 1; i >= 0; i--)
        if (hypot(known[i].x - x, known[i].y - y) < r) known_remove(i);
}

void search_forget(double x, double y) { known_forget_near(x, y, 150.0); }

/* merge in the scan result: newly seen ones are added (replacing old ones nearby); old positions not seen during a full turn are removed */
static void known_update(const search_target_t *c, int k, double rx, double ry)
{
    known_init();
    if (last_scan_complete) {
        for (int i = n_known - 1; i >= 0; i--) {
            if (hypot(known[i].x - rx, known[i].y - ry) > US_OFFSET_MM + SEARCH_MAX_RANGE_MM - 50.0) continue;   /* too far, couldn't be seen anyway (2026-12-19: measured from the axle, was range − 150: with a 170 mm range that was only 2 cm) */
            bool seen = false;
            for (int j = 0; j < k && !seen; j++) seen = hypot(c[j].x - known[i].x, c[j].y - known[i].y) < 150.0;
            if (!seen) known_remove(i);
        }
    }
    for (int j = 0; j < k; j++) {
        known_forget_near(c[j].x, c[j].y, 150.0);
        if (n_known < MAX_KNOWN) { known[n_known].x = c[j].x; known[n_known].y = c[j].y; n_known++; }
    }
}

/* distance from a point to a line segment */
static double seg_dist(double px, double py, double ax, double ay, double bx, double by)
{
    double vx = bx - ax, vy = by - ay, L2 = vx * vx + vy * vy;
    double t = L2 > 0 ? clampd(((px - ax) * vx + (py - ay) * vy) / L2, 0, 1) : 0;
    return hypot(px - (ax + t * vx), py - (ay + t * vy));
}

/* driving from a to b, the first known object hit on the way; -1 if none */
static int first_block(double ax, double ay, double bx, double by)
{
    if (hypot(bx - ax, by - ay) < 1) return -1;
    double ex = bx, ey = by;
    int best = -1;
    double best_t = 1e9;
    for (int i = 0; i < n_known; i++) {
        if (hypot(known[i].x - ax, known[i].y - ay) < SEARCH_AVOID_MM) continue;   /* already right next to it, nothing we can do */
        if (seg_dist(known[i].x, known[i].y, ax, ay, ex, ey) >= SEARCH_AVOID_MM) continue;
        double t = hypot(known[i].x - ax, known[i].y - ay);
        if (t < best_t) { best_t = t; best = i; }
    }
    return best;
}

static bool inside_field(double x, double y)
{
    double m = ROBOT_HALF_WIDTH_MM + 30.0;
    return x > m && x < FIELD_WIDTH_MM - m && y > m && y < MIDLINE_Y_MM - MIDLINE_STOP_MM - ROBOT_FRONT_MM - 30.0;
}

move_result_t search_goto(double x, double y, bool allow_reverse)
{
    known_init();
    pose_t p;
    position_get(&p);
    int b = first_block(p.x, p.y, x, y);
    if (b >= 0) {
        /* try detour points in rings around the blocking object (every 30°, 3 radii), pick the one where neither leg hits anything and the total path is shortest */
        double best_len = 1e9, vx = 0, vy = 0;
        for (double k = 1.3; k <= 2.7; k += 0.7) {
            for (int a = 0; a < 360; a += 30) {
                double cx = known[b].x + cos(DEG2RAD(a)) * SEARCH_AVOID_MM * k;
                double cy = known[b].y + sin(DEG2RAD(a)) * SEARCH_AVOID_MM * k;
                if (!inside_field(cx, cy)) continue;
                if (first_block(p.x, p.y, cx, cy) >= 0 || first_block(cx, cy, x, y) >= 0) continue;
                double len = hypot(cx - p.x, cy - p.y) + hypot(x - cx, y - cy);
                if (len < best_len) { best_len = len; vx = cx; vy = cy; }
            }
        }
        if (best_len < 1e9) {
            LOG("search", "path blocked by object near (%.0f, %.0f) -> detour via (%.0f, %.0f)",
                known[b].x, known[b].y, vx, vy);
            move_result_t r = move_goto(vx, vy, DRIVE_MAX_SPEED, false);
            if (r != MOVE_OK) return r;
        } else {
            LOG("search", "path blocked by object near (%.0f, %.0f), no detour found, go straight",
                known[b].x, known[b].y);
        }
    }
    return move_goto(x, y, DRIVE_MAX_SPEED, allow_reverse);
}

/* ---------------- Scanning ---------------- */

/* Starting at start_deg (absolute field angle), turn in place at constant speed by span_deg (positive = counter-clockwise), recording the ultrasonic while turning.
 * With stop_near = true, stop at once when an object is seen within SEARCH_STANDOFF_MM of the axle, so the claws don't sweep into it.
 * Returns the number of readings; -1 = time up / program ending. */
static int scan_sweep(double start_deg, double span_deg, bool stop_near)
{
    if (!wait_safety()) return -1;
    pose_t p;
    position_get(&p);
    if (fabs(wrap_deg(start_deg - p.theta)) > TURN_TOL_DEG) {
        move_result_t r = move_turn_to(start_deg, TURN_MAX_SPEED);
        if (r == MOVE_ABORT_GAMEOVER) return -1;
    }

    const int    dir  = span_deg >= 0 ? 1 : -1;
    const double span = fabs(span_deg);
    const double h0   = position_heading_cont();
    const double rate = 2.0 * SEARCH_SCAN_SPEED * MM_PER_COUNT / AXLE_TRACK_MM;   /* rad/s */
    const uint64_t t0 = now_ms();
    const uint64_t timeout = (uint64_t)(DEG2RAD(span) / rate * 2000.0) + 2000;

    sensor_snapshot_t s;
    state_get_sensors(&s);
    uint32_t seq = s.seq, us_seq = s.us_seq;
    last_scan_complete = false;
    double best_turned = 0;
    uint64_t progress_t = t0;
    int n = 0, near_hits = 0;

    for (;;) {
        if (game_is_over() || !system_running()) { drive_stop(STOP_BRAKE); return -1; }
        if (drive_set(-dir * SEARCH_SCAN_SPEED, dir * SEARCH_SCAN_SPEED) != 0) {
            LOG("search", "scan interrupted (safety override)");
            break;
        }
        /* producer / consumer: block waiting for the sensors thread's next snapshot, no busy waiting */
        if (!state_wait_sensors(seq, &s, 100)) continue;
        seq = s.seq;

        double turned = (position_heading_cont() - h0) * dir;
        uint64_t now = now_ms();
        if (turned >= span) { last_scan_complete = true; break; }
        if (turned > best_turned + 1.0) { best_turned = turned; progress_t = now; }
        else if (now - progress_t > 800) { LOG("search", "scan stalled at %.0f deg (hit something?)", turned); break; }
        if (now - t0 > timeout) { LOG("search", "scan timeout"); break; }

        if (s.us_seq == us_seq || n >= MAX_SAMPLES) continue;   /* no new ultrasonic reading yet */
        us_seq = s.us_seq;

        position_get(&p);
        sample_t *q = &buf[n++];
        q->th = p.theta;
        q->sx = p.x + US_OFFSET_MM * cos(DEG2RAD(p.theta));
        q->sy = p.y + US_OFFSET_MM * sin(DEG2RAD(p.theta));
        q->d  = s.us_mm;
        q->obj = classify(q);

        /* only stop after 2 readings in a row of a very close object (1 could be noise; 2 also meets SEARCH_MIN_HITS) */
        near_hits = (q->obj && US_OFFSET_MM + q->d + OBJ_RADIUS_MM < SEARCH_STANDOFF_MM) ? near_hits + 1 : 0;
        if (stop_near && near_hits >= 2) {
            LOG("search", "object close (%.0f mm) at %.0f deg, stop turning", q->d, q->th);
            break;
        }
    }
    drive_stop(STOP_BRAKE);
    sleep_ms(100);   /* settle */
    return n;
}

/* turn a stretch [a, b] of object readings into one candidate */
static bool make_candidate(int a, int b, double step_deg, search_target_t *out)
{
    int hits = 0, imin = a;
    double sx = 0, sy = 0;
    for (int i = a; i <= b; i++) {
        if (!buf[i].obj) continue;
        hits++;
        sx += buf[i].sx; sy += buf[i].sy;
        if (buf[i].d < buf[imin].d || !buf[imin].obj) imin = i;
    }
    if (hits < SEARCH_MIN_HITS) return false;
    sx /= hits; sy /= hits;

    double dth     = wrap_deg(buf[b].th - buf[a].th);
    double bearing = buf[a].th + dth / 2.0;                         /* middle angle of this stretch */
    double span    = fabs(dth) + step_deg;
    double d       = buf[imin].d;
    double width   = d * DEG2RAD(fmax(0.0, span - 2.0 * US_BEAM_HALF_DEG));
    double ox = sx + (d + OBJ_RADIUS_MM) * cos(DEG2RAD(bearing));
    double oy = sy + (d + OBJ_RADIUS_MM) * sin(DEG2RAD(bearing));

    if (width > SEARCH_MAX_OBJ_WIDTH_MM) {
        LOG("search", "  reject (%.0f, %.0f): %.0f mm wide, too big for a 5 cm object", ox, oy, width);
        return false;
    }
    if (!in_object_area(ox, oy)) return false;
    if (is_failed_spot(ox, oy)) {
        LOG("search", "  skip (%.0f, %.0f): failed to grab here twice", ox, oy);
        return false;
    }
    pose_t p;
    position_get(&p);
    *out = (search_target_t){ ox, oy, hypot(ox - p.x, oy - p.y), width, hits };
    return true;
}

/* split consecutive object readings into stretches (one missing reading allowed; a big jump in distance splits it) */
static int extract(int n, search_target_t *cands, int max)
{
    /* for tuning: SEARCH_DUMP=1 ./robot search prints every reading (angle, reading, expected wall distance, object or not) */
    static int dump = -1;
    if (dump < 0) dump = getenv("SEARCH_DUMP") != NULL;
    for (int i = 0; dump && i < n; i++)
        LOG("search", "    th=%7.1f  us=%6.0f  wall=%6.0f  %s", buf[i].th, buf[i].d,
            expected_wall(buf[i].sx, buf[i].sy, buf[i].th), buf[i].obj ? "OBJ" : "");

    double step = n > 1 ? fabs(wrap_deg(buf[n - 1].th - buf[0].th)) / (n - 1) : 2.0;
    if (step < 0.5) step = 2.0;
    int cnt = 0, start = -1, last = -1;
    for (int k = 0; k <= n && cnt < max; k++) {
        bool o = k < n && buf[k].obj;
        if (o) {
            if (start >= 0 && fabs(buf[k].d - buf[last].d) > 100.0) {   /* two different objects one after the other */
                if (make_candidate(start, last, step, &cands[cnt])) cnt++;
                start = -1;
            }
            if (start < 0) start = k;
            last = k;
            continue;
        }
        bool single_gap = k == last + 1 && k + 1 < n && buf[k + 1].obj;
        if (start >= 0 && !single_gap) {
            if (make_candidate(start, last, step, &cands[cnt])) cnt++;
            start = -1;
        }
    }
    return cnt;
}

/* ---------------- Observation points ---------------- */

static void clamp_to_safe(double *x, double *y)
{
    *x = clampd(*x, safe_xmin(), safe_xmax());
    *y = clampd(*y, safe_ymin(), safe_ymax());
}

static void next_obs_point(int phase, double *x, double *y)
{
    if (phase == 1) {
        static const double pts[][2] = SEARCH_P1_POINTS;
        const int np = sizeof pts / sizeof pts[0];
        *x = FX(pts[p1_idx % np][0]);
        *y = pts[p1_idx % np][1];
        p1_idx++;
    } else {
        /* zig-zag: start at the back row on the start-area side, then row by row forward */
        double x0 = safe_xmin(), x1 = safe_xmax(), y0 = safe_ymin(), y1 = safe_ymax();
        int nx = (int)ceil((x1 - x0) / SEARCH_STEP_MM) + 1;
        int ny = (int)ceil((y1 - y0) / SEARCH_STEP_MM) + 1;
        int k = p2_idx % (nx * ny), row = k / nx, col = k % nx;
        if (row % 2) col = nx - 1 - col;
        double xr1 = x0 + (x1 - x0) * (nx > 1 ? (double)col / (nx - 1) : 0.5);   /* x in Robot 1 view */
        *x = FX(xr1);
        *y = y0 + (y1 - y0) * (ny > 1 ? (double)row / (ny - 1) : 0.5);
        p2_idx++;
    }
    clamp_to_safe(x, y);
}

/* ---------------- Public functions ---------------- */

int search_find(search_target_t *out)
{
    bool here_first = true;
    while (wait_safety()) {
        int phase = scans_done < SEARCH_PHASE1_SCANS ? 1 : 2;
        pose_t p;
        position_get(&p);

        /* first try the current position (e.g. just after shooting at the shooting spot); if it is safe, scan right here and save a trip */
        if (!(here_first && safe_spot(p.x, p.y))) {
            double gx, gy;
            next_obs_point(phase, &gx, &gy);
            LOG("search", "phase %d: go to observation point (%.0f, %.0f)", phase, gx, gy);
            /* don't reverse: the robot is long, and the turn in place before reversing easily swings the claws into a wall; driving forward also lets the ultrasonic see ahead */
            move_result_t r = search_goto(gx, gy, false);
            if (r == MOVE_ABORT_GAMEOVER) return -1;
            position_get(&p);
            if (r != MOVE_OK && !safe_spot(p.x, p.y)) {
                LOG("search", "goto: %s at (%.0f, %.0f) th=%.0f, back off 10 cm and try next point",
                    move_result_str(r), p.x, p.y, p.theta);
                /* 2026-12-12: stuck usually means the claws are pushing a wall and can't turn in place. Without backing off first, it gets stuck at the same place for the next point too, again and again */
                if (r == MOVE_STALLED) move_back_off(100.0, DRIVE_EMPTY_SPEED);
                here_first = false;
                continue;
            }
        }
        here_first = false;

        scans_done++;
        LOG("search", "scan #%d (phase %d) at (%.0f, %.0f), %d s left",
            scans_done, phase, p.x, p.y, game_time_left_ms() / 1000);
        int n = scan_sweep(p.theta, 360.0, true);
        if (n < 0) return -1;

        search_target_t c[MAX_CANDS];
        int k = extract(n, c, MAX_CANDS);
        known_update(c, k, p.x, p.y);
        int best = -1;
        for (int i = 0; i < k; i++) {
            LOG("search", "  candidate (%.0f, %.0f) range %.0f, width %.0f, %d hits",
                c[i].x, c[i].y, c[i].range_mm, c[i].width_mm, c[i].hits);
            if (best < 0 || c[i].range_mm < c[best].range_mm) best = i;
        }
        if (best >= 0) { *out = c[best]; return 0; }
        LOG("search", "  nothing found (%d readings)", n);
    }
    return -1;
}

/* 2026-12-19: front drives forward smoothly and watches the ultrasonic while driving. A floor echo moves with the robot
 * (its reading stays the same), a real object gets closer by the distance driven. A reading is accepted as the object
 * when, over the last FRONT_CONFIRM_MM of driving, it dropped by about that distance; then the target distance is set so
 * the robot slows down and stops with the object at the grab point, without stopping in between. */
#define FRONT_HIST 64
typedef struct {
    double done[FRONT_HIST]; double d[FRONT_HIST]; int n;
    double gap0; bool found; double last_d; double found_at;
    double prev_us_done; double prev_us;
    double max;                     /* never drive further than this, a fence may be right behind the object */
} front_watch_t;

static double front_watch(double done, const sensor_snapshot_t *s, void *vctx)
{
    front_watch_t *w = vctx;
    const double d = s->us_mm;
    if (d == w->prev_us && done - w->prev_us_done < 5.0) return -1;   /* same reading as last period, nothing new */
    w->prev_us = d; w->prev_us_done = done;
    const bool ok = d >= 0 && d <= FRONT_MAX_MM && !(d >= SEARCH_US_GHOST_LO_MM && d <= SEARCH_US_GHOST_HI_MM);
    if (w->found) {
        /* keep following the object: accept readings close to where it should be */
        double expect = w->last_d - (done - w->found_at);
        if (ok && fabs(d - expect) < 30.0) { w->last_d = d; w->found_at = done; }
        return fmin(w->found_at + w->last_d - w->gap0, w->max);
    }
    if (w->n == FRONT_HIST) { memmove(w->done, w->done + 1, sizeof(double) * (FRONT_HIST - 1)); memmove(w->d, w->d + 1, sizeof(double) * (FRONT_HIST - 1)); w->n--; }
    w->done[w->n] = done; w->d[w->n] = ok ? d : -1; w->n++;
    if (!ok) return -1;
    /* the newest sample at least FRONT_CONFIRM_MM back */
    for (int i = w->n - 2; i >= 0; i--) {
        const double moved = done - w->done[i];
        if (moved < FRONT_CONFIRM_MM) continue;
        if (w->d[i] < 0) return -1;
        const double drop = w->d[i] - d;
        if (fabs(drop - moved) <= 0.4 * moved + 10.0) {
            LOG("approach", "%.0f -> %.0f mm while driving %.0f mm: it gets closer, it is the object", w->d[i], d, moved);
            w->found = true; w->last_d = d; w->found_at = done;
            LOG("approach", "object about %.0f mm ahead, stop in %.0f mm", d, d - w->gap0);
            return fmin(done + d - w->gap0, w->max);
        }
        return -1;
    }
    return -1;
}

/* Drive forward at most max_mm; stop smoothly with the object at the grab point once the ultrasonic confirms it
 * (*found = true). Used by front (main.c) and the last stretch of search_approach. */
move_result_t approach_confirm(double max_mm, bool *found)
{
    static front_watch_t w;
    memset(&w, 0, sizeof w);
    w.gap0 = GRAB_REACH_MM - US_OFFSET_MM - OBJ_RADIUS_MM;   /* object face → sensor when the object sits at the grab point */
    w.prev_us = -999;
    w.max = max_mm;
    move_result_t r = move_straight_watch(max_mm, SEARCH_APPROACH_SPEED, front_watch, &w);
    *found = w.found;
    return r;
}

move_result_t search_approach(search_target_t *t)
{
    pose_t p;
    position_get(&p);
    LOG("search", "approach (%.0f, %.0f)", t->x, t->y);

    /* 1. face the object, drive (or reverse) until the axle is SEARCH_STANDOFF_MM from it */
    move_result_t r = move_turn_to(RAD2DEG(atan2(t->y - p.y, t->x - p.x)), TURN_MAX_SPEED);
    if (r != MOVE_OK) return r;
    r = move_straight(hypot(t->x - p.x, t->y - p.y) - SEARCH_STANDOFF_MM, DRIVE_EMPTY_SPEED);
    if (r != MOVE_OK) return r;

    /* 2. scan again up close ±SEARCH_REFINE_HALF_DEG to correct the bearing (a scan from far away has a big angle error) */
    position_get(&p);
    double bearing = RAD2DEG(atan2(t->y - p.y, t->x - p.x));
    int n = scan_sweep(bearing - SEARCH_REFINE_HALF_DEG, 2.0 * SEARCH_REFINE_HALF_DEG, false);
    if (n < 0) return MOVE_ABORT_GAMEOVER;
    search_target_t c[MAX_CANDS];
    int k = extract(n, c, MAX_CANDS), best = -1;
    double best_d = SEARCH_REFINE_GATE_MM;
    for (int i = 0; i < k; i++) {
        double e = hypot(c[i].x - t->x, c[i].y - t->y);
        if (e < best_d) { best_d = e; best = i; }
    }
    if (best < 0) { LOG("search", "lost it in the close-up scan"); return MOVE_ERROR; }
    LOG("search", "refined (%.0f, %.0f) -> (%.0f, %.0f)", t->x, t->y, c[best].x, c[best].y);
    *t = c[best];

    /* 3. aim, drive slowly until the axle is GRAB_REACH_MM in front of the object.
     *    2026-12-13: while searching the claws stay at the rest position (fully open blocks the ultrasonic), they only open here */
    if (GRIP_LOOK_CLOSED) gripper_open();
    position_get(&p);
    r = move_turn_to(RAD2DEG(atan2(t->y - p.y, t->x - p.x)), TURN_MAX_SPEED / 2);
    if (r != MOVE_OK) return r;
    position_get(&p);
    /* 2026-12-19 (Felix): last stretch with the same logic as front: drive forward, accept the object only when the ultrasonic reading
     * drops with the distance driven (a floor echo does not), then stop smoothly at the grab point */
    double to_grab = hypot(t->x - p.x, t->y - p.y) - GRAB_REACH_MM;
    bool found = false;
    r = approach_confirm(fmax(to_grab, 0.0) + SEARCH_CONFIRM_EXTRA_MM, &found);
    if (r == MOVE_OK && !found) {
        LOG("search", "approach: object not confirmed by the ultrasonic (expected %.0f mm ahead) -> not there", to_grab);
        return MOVE_ERROR;
    }
    if (r == MOVE_OK) known_forget_near(t->x, t->y, 150.0);   /* it is about to be grabbed, no need to drive around it any more */
    return r;
}

void search_mark_failed(const search_target_t *t)
{
    for (int i = 0; i < n_failed; i++)
        if (hypot(t->x - failed[i].x, t->y - failed[i].y) < SEARCH_FAIL_RADIUS_MM) { failed[i].fails++; return; }
    if (n_failed < MAX_FAILED) failed[n_failed++] = (typeof(failed[0])){ t->x, t->y, 1 };
}