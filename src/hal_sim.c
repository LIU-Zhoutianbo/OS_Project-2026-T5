/*
 * hal_sim.c — simulator backend (make SIM=1)
 *
 * One 1 kHz simulation thread handles:
 *   - motor first-order speed response, run-to-position, mechanism limits (the gripper/launcher arm stops when it hits the end)
 *   - differential-drive chassis kinematics, the right wheel is deliberately 1.5% bigger than the left (simulates slipping / wheel size error, to test the gyro correction)
 *   - gyro: true heading + drift + quantised to 1° (same as the EV3)
 *   - ultrasonic: ray-cast forward from the sensor position to the four walls; game objects inside the beam ±SIM_US_BEAM_DEG also reflect
 *   - 5 game objects: positions deliberately a few cm off the starting positions in config; the robot body pushes them away,
 *     an object can get in between the two open claws, and is grabbed when the gripper closes
 *   - side golf club (changed back to the motor driving the club directly on 2026-12-12): turning backwards gets stuck at the ready position (lo = stop block behind),
 *     when turning forward past LAUNCH_HIT_DEG (club vertical), an object standing in front of the club head is hit away (prints the direction), otherwise it prints miss
 *   - SIM_TRACE=filename: every 50 ms writes the true pose and the object positions to a CSV, which can be used to plot the path
 *   - colour sensor: returns black on the middle line
 *   - hitting a wall: the body can't go through the wall, the wall "straightens" it, the drive wheels stop → wall alignment can be tested
 */
#include "hal.h"
#include "config.h"
#include "common.h"
#include "robot_state.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>

#define SIM_DT_MS      1
#define SIM_TAU_S      0.05     /* motor speed time constant */
#define SIM_MAX_SPEED  1050.0
#define SIM_RIGHT_SLIP 1.015
#define SIM_GYRO_DRIFT_DPS (0.3 / 60.0)
#define SIM_US_BEAM_DEG    12.0
#define SIM_N_OBJ          5

typedef enum { MODE_IDLE, MODE_FOREVER, MODE_TO_POS } sim_mode_t;

typedef struct {
    double     pos, vel, speed_sp, target;
    sim_mode_t mode;
    double     lo, hi;          /* mechanism limits */
} sim_motor_t;

static pthread_mutex_t sim_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_t       sim_th;
static atomic_bool    sim_run;
static sim_motor_t     mot[MOTOR_COUNT];
static double          tx, ty, tth;       /* true pose: mm, mm, rad (CCW) */
static double          sim_time_s;

/* game objects (starting positions in Robot 1 view + a deliberate offset; FX is applied in hal_init) */
typedef struct { double x, y; bool alive; } sim_obj_t;
static sim_obj_t obj[SIM_N_OBJ] = {
    {  640.0, 470.0, true }, {  550.0, 160.0, true }, { 1070.0, 450.0, true },
    { 1040.0, 660.0, true }, { 1080.0, 170.0, true },
};
static int  held = -1;          /* the one held in the claws */
static FILE *trace;             /* SIM_TRACE */
static int  launch_k = 0;       /* how many times the club has swung */
static bool arm_past_hit;       /* the club is now in front of vertical (swung out); only counts as the next swing after it is pulled back behind vertical */

const char *hal_backend_name(void) { return "simulator"; }
bool hal_motor_present(motor_id_t m)   { return m < MOTOR_COUNT; }
bool hal_sensor_present(sensor_id_t s) { return s < SENSOR_COUNT; }
int  hal_motor_max_speed(motor_id_t m) { (void)m; return (int)SIM_MAX_SPEED; }

/* how far the body's four corners go into a wall at most (> 0 means hitting a wall) */
static double penetration(double x, double y, double th)
{
    const double lx[4] = { ROBOT_FRONT_MM, ROBOT_FRONT_MM, -ROBOT_BACK_MM, -ROBOT_BACK_MM };
    const double ly[4] = { ROBOT_HALF_WIDTH_MM, -ROBOT_HALF_WIDTH_MM, ROBOT_HALF_WIDTH_MM, -ROBOT_HALF_WIDTH_MM };
    double c = cos(th), s = sin(th), worst = 0;
    for (int i = 0; i < 4; i++) {
        double wx = x + lx[i] * c - ly[i] * s;
        double wy = y + lx[i] * s + ly[i] * c;
        worst = fmax(worst, fmax(-wx, wx - FIELD_WIDTH_MM));
        worst = fmax(worst, fmax(-wy, wy - FIELD_LENGTH_MM));
    }
    return worst;
}

static void step_motor(sim_motor_t *m, double dt)
{
    double des = 0;
    if (m->mode == MODE_FOREVER) des = m->speed_sp;
    else if (m->mode == MODE_TO_POS) {
        double err = m->target - m->pos;
        if (fabs(err) < 1.0) { m->mode = MODE_IDLE; m->vel = 0; }
        else des = copysign(fmin(m->speed_sp, fabs(err) * 20.0 + 20.0), err);
    }
    m->vel += (des - m->vel) * (dt / SIM_TAU_S);
}

/* object in robot coordinates: lx forward, ly left */
static void to_robot(double ox, double oy, double *lx, double *ly)
{
    double c = cos(tth), s = sin(tth), dx = ox - tx, dy = oy - ty;
    *lx = dx * c + dy * s;
    *ly = -dx * s + dy * c;
}

/* inside the simulator the gripper coordinate is "up = close"; in the program the GRIP_OPEN_POS direction = open → the sign may need to be flipped */
#define GRIP_SIM_SIGN ((GRIP_OPEN_POS) > (GRIP_CLOSE_POS) ? -1 : 1)
static int msign(motor_id_t m) { return m == MOTOR_GRIPPER ? GRIP_SIM_SIGN : 1; }

static bool in_claw(int i)
{
    double lx, ly;
    to_robot(obj[i].x, obj[i].y, &lx, &ly);
    return fabs(lx - GRAB_REACH_MM) < 45.0 && fabs(ly) < 45.0;
}

/* gripper / launcher arm / robot body pushing objects (called inside sim_lock) */
static void objects_step(void)
{
    sim_motor_t *g = &mot[MOTOR_GRIPPER], *l = &mot[MOTOR_LAUNCHER];
    double grip = g->pos - g->lo;                 /* 0 = fully open */
    bool claw_has = held >= 0;
    for (int i = 0; i < SIM_N_OBJ && !claw_has; i++) claw_has = obj[i].alive && in_claw(i);
    /* something in the claws → blocked early (stops at 80%, same as the original simulation); nothing → can close all the way */
    g->hi = g->lo + (claw_has ? GRIP_RANGE_DEG * 0.8 : GRIP_RANGE_DEG + 20.0);

    if (held < 0 && grip > GRIP_RANGE_DEG * 0.7)
        for (int i = 0; i < SIM_N_OBJ; i++)
            if (obj[i].alive && in_claw(i)) { held = i; LOG("sim", "object %d grabbed", i); break; }
    if (held >= 0 && grip < GRIP_RANGE_DEG * 0.4) held = -1;   /* opened → the object stays between the two claws */
    if (held >= 0) {
        obj[held].x = tx + GRAB_REACH_MM * cos(tth);
        obj[held].y = ty + GRAB_REACH_MM * sin(tth);
    }

    /* side club: swings forward, passes vertical (LAUNCH_HIT_DEG) → hits the object in front of the club head */
    double arm = l->pos - l->lo;                  /* how many degrees it has turned forward from the ready position */
    if (arm_past_hit && arm < LAUNCH_HIT_DEG - 20.0) arm_past_hit = false;   /* pulled back */
    if (!arm_past_hit && arm >= LAUNCH_HIT_DEG) {
        arm_past_hit = true;
        int k = ++launch_k;
        int hit = -1;
        for (int i = 0; i < SIM_N_OBJ; i++) {
            if (!obj[i].alive || i == held) continue;
            double lx, ly;
            to_robot(obj[i].x, obj[i].y, &lx, &ly);
            /* object centre must be 0 to radius+15 mm in front of the club head's front edge, and within 35 mm left/right of the club head centre (club face is 7 cm wide) */
            double d = lx - SWING_X_MM;
            if (d > 0 && d < OBJ_RADIUS_MM + 15.0 && fabs(ly - SWING_Y_MM) < 35.0) { hit = i; break; }
        }
        if (hit < 0) {
            LOG("sim", "club swing #%d: miss (no object in front of the club head)", k);
        } else {
            obj[hit].alive = false;
            double h = tth + DEG2RAD(LAUNCH_HEADING_OFFSET_DEG);
            double ty_t = OPP_START_Y_MM;
            double xr = fabs(sin(h)) > 1e-3 ? obj[hit].x + (ty_t - obj[hit].y) / tan(h) : NAN;
            LOG("sim", "club swing #%d: object %d HIT from (%.0f, %.0f) heading %.0f deg -> crosses y=%.0f at x=%.0f "
                "(opponent start area x=%.0f..%.0f)", k, hit, obj[hit].x, obj[hit].y, wrap_deg(RAD2DEG(h)), ty_t, xr,
                FX(OPP_START_X_MM) - START_AREA_MM / 2, FX(OPP_START_X_MM) + START_AREA_MM / 2);
        }
    }

    /* the robot body pushes objects away (the space between the two open claws is empty, an object can get in) */
    const double r = OBJ_RADIUS_MM;
    bool open = grip < GRIP_RANGE_DEG * 0.5;
    for (int i = 0; i < SIM_N_OBJ; i++) {
        if (!obj[i].alive || i == held) continue;
        double lx, ly;
        to_robot(obj[i].x, obj[i].y, &lx, &ly);
        if (lx < -ROBOT_BACK_MM - r || lx > ROBOT_FRONT_MM + r || fabs(ly) > ROBOT_HALF_WIDTH_MM + r) continue;
        if ((open || claw_has) && lx > GRAB_REACH_MM - 45.0 && fabs(ly) < ROBOT_HALF_WIDTH_MM - 25.0 - r) continue;
        double pf = ROBOT_FRONT_MM + r - lx, pb = lx + ROBOT_BACK_MM + r;
        double ps = ROBOT_HALF_WIDTH_MM + r - fabs(ly);
        if (pf <= pb && pf <= ps) lx += pf;
        else if (pb <= ps)         lx -= pb;
        else                       ly += copysign(ps, ly);
        double c = cos(tth), s = sin(tth);
        double nx = tx + lx * c - ly * s, ny = ty + lx * s + ly * c;
        nx = clampd(nx, r, FIELD_WIDTH_MM - r);
        ny = clampd(ny, r, FIELD_LENGTH_MM - r);
        static double bx[SIM_N_OBJ], by[SIM_N_OBJ];      /* how far it has been pushed in total, printed every 2 cm */
        if (bx[i] == 0 && by[i] == 0) { bx[i] = obj[i].x; by[i] = obj[i].y; }
        obj[i].x = nx; obj[i].y = ny;
        if (hypot(nx - bx[i], ny - by[i]) > 20.0) {
            LOG("sim", "object %d pushed by the robot to (%.0f, %.0f)", i, nx, ny);
            bx[i] = nx; by[i] = ny;
        }
    }
}

static void *sim_thread(void *arg)
{
    (void)arg;
    struct timespec next;
    periodic_init(&next);
    const double dt = SIM_DT_MS / 1000.0;
    while (sim_run) {
        pthread_mutex_lock(&sim_lock);
        sim_time_s += dt;
        for (int i = 0; i < MOTOR_COUNT; i++) step_motor(&mot[i], dt);

        /* gripper / club blocker: mechanism limits (the blocker only gets stuck at the calibration point when turning backwards) */
        for (int i = MOTOR_GRIPPER; i <= MOTOR_LAUNCHER; i++) {
            sim_motor_t *m = &mot[i];
            double np = m->pos + m->vel * dt;
            if (np < m->lo || np > m->hi) { np = clampd(np, m->lo, m->hi); m->vel = 0; }
            m->pos = np;
        }

        /* chassis */
        double vl = mot[MOTOR_LEFT].vel * MM_PER_COUNT;
        double vr = mot[MOTOR_RIGHT].vel * MM_PER_COUNT * SIM_RIGHT_SLIP;
        double v = (vl + vr) / 2.0, w = (vr - vl) / AXLE_TRACK_MM;
        double nth = tth + w * dt;
        double nx = tx + v * dt * cos(tth + w * dt / 2);
        double ny = ty + v * dt * sin(tth + w * dt / 2);
        double pen_now = penetration(tx, ty, tth);
        if (penetration(nx, ny, nth) <= fmax(pen_now, 0.0) + 1e-9) {
            tx = nx; ty = ny; tth = nth;
            mot[MOTOR_LEFT].pos  += mot[MOTOR_LEFT].vel * dt;
            mot[MOTOR_RIGHT].pos += mot[MOTOR_RIGHT].vel * dt;
        } else {
            /* hitting a wall: the wheels stop, the wall pushes the body to be perpendicular to the wall */
            double sq = round(tth / (M_PI / 2)) * (M_PI / 2);
            double cand = tth + clampd(sq - tth, -DEG2RAD(40) * dt, DEG2RAD(40) * dt);
            if (fabs(v) > 1 && penetration(tx, ty, cand) <= fmax(pen_now, 0.0) + 0.05) tth = cand;
            mot[MOTOR_LEFT].vel *= 0.5;
            mot[MOTOR_RIGHT].vel *= 0.5;
        }
        objects_step();
        static int tick;
        if (trace && ++tick % 50 == 0) {
            /* t, x, y, θ, gripper (0=open..1=closed), launcher arm angle, held, for each object x, y, alive */
            fprintf(trace, "%.2f,%.1f,%.1f,%.1f,%.2f,%.0f,%d", log_time_s(), tx, ty, wrap_deg(RAD2DEG(tth)),
                    (mot[MOTOR_GRIPPER].pos - mot[MOTOR_GRIPPER].lo) / (GRIP_RANGE_DEG ? GRIP_RANGE_DEG : 1),
                    mot[MOTOR_LAUNCHER].pos - mot[MOTOR_LAUNCHER].lo, held);
            for (int i = 0; i < SIM_N_OBJ; i++) fprintf(trace, ",%.0f,%.0f,%d", obj[i].x, obj[i].y, obj[i].alive);
            fputc('\n', trace);
        }
        pthread_mutex_unlock(&sim_lock);
        periodic_wait(&next, SIM_DT_MS);
    }
    return NULL;
}

int hal_init(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) mot[i] = (sim_motor_t){ .lo = -1e9, .hi = 1e9 };
    /* gripper (2026-12-12): fully closed at start-up; in the simulator's internal coordinates lo = fully open, up = close, which differs from the program's angle by GRIP_SIM_SIGN */
    mot[MOTOR_GRIPPER].pos = 0;
    mot[MOTOR_GRIPPER].lo = -GRIP_RANGE_DEG;
    mot[MOTOR_GRIPPER].hi = 20;
    /* club: at start-up it is 30° in front of the ready position, turning back to lo (the stop block behind) gets stuck; forward it turns at most to hi */
    mot[MOTOR_LAUNCHER].pos = 30;
    mot[MOTOR_LAUNCHER].lo = 0;
    mot[MOTOR_LAUNCHER].hi = LAUNCH_ANGLE_DEG + 60.0;
    tx = FX(START_X_MM); ty = START_Y_HERE; tth = DEG2RAD(FTH(START_THETA_DEG));
    for (int i = 0; i < SIM_N_OBJ; i++) obj[i].x = FX(obj[i].x);
    const char *tf = getenv("SIM_TRACE");
    if (tf && (trace = fopen(tf, "w")) != NULL) {
        fprintf(trace, "t,x,y,th,grip,arm,held");
        for (int i = 0; i < SIM_N_OBJ; i++) fprintf(trace, ",o%dx,o%dy,o%da", i, i, i);
        fputc('\n', trace);
    }
    srand(1234);
    sim_run = true;
    if (thread_start(&sim_th, sim_thread, NULL, 0, "sim") != 0) return -1;
    LOG("hal", "simulator started: right wheel %+.1f%% slip, gyro drift %.1f deg/min",
        (SIM_RIGHT_SLIP - 1) * 100, SIM_GYRO_DRIFT_DPS * 60);
    return 0;
}

void hal_shutdown(void)
{
    sim_run = false;
    pthread_join(sim_th, NULL);
    pthread_mutex_lock(&sim_lock);
    LOG("sim", "true final pose: x=%.1f y=%.1f th=%.1f", tx, ty, wrap_deg(RAD2DEG(tth)));
    if (trace) { fclose(trace); trace = NULL; }
    for (int i = 0; i < SIM_N_OBJ; i++)
        LOG("sim", "object %d: %s (%.0f, %.0f)", i, obj[i].alive ? "still on field at" : "launched, last at", obj[i].x, obj[i].y);
    pthread_mutex_unlock(&sim_lock);
}

int hal_motor_run_forever(motor_id_t m, int speed)
{
    if (m >= MOTOR_COUNT || game_is_over()) return -1;
    pthread_mutex_lock(&sim_lock);
    mot[m].mode = MODE_FOREVER;
    mot[m].speed_sp = clampd(speed * msign(m), -SIM_MAX_SPEED, SIM_MAX_SPEED);
    pthread_mutex_unlock(&sim_lock);
    return 0;
}

int hal_motor_run_direct(motor_id_t m, int duty_pct)
{
    return hal_motor_run_forever(m, (int)(SIM_MAX_SPEED * duty_pct / 100.0));
}

int hal_motor_run_to_abs(motor_id_t m, int pos, int speed, stop_mode_t end)
{
    (void)end;
    if (m >= MOTOR_COUNT || game_is_over()) return -1;
    pthread_mutex_lock(&sim_lock);
    mot[m].mode = MODE_TO_POS;
    mot[m].target = pos * msign(m);
    mot[m].speed_sp = clampd(abs(speed), 0, SIM_MAX_SPEED);
    pthread_mutex_unlock(&sim_lock);
    return 0;
}

int hal_motor_stop(motor_id_t m, stop_mode_t mode)
{
    if (m >= MOTOR_COUNT) return -1;
    pthread_mutex_lock(&sim_lock);
    mot[m].mode = MODE_IDLE;
    if (mode != STOP_COAST) mot[m].vel = 0;
    pthread_mutex_unlock(&sim_lock);
    return 0;
}

void hal_stop_all(stop_mode_t mode)
{
    for (int i = 0; i < MOTOR_COUNT; i++) hal_motor_stop((motor_id_t)i, mode);
}

int hal_motor_get_pos(motor_id_t m, int *pos)
{
    if (m >= MOTOR_COUNT) return -1;
    pthread_mutex_lock(&sim_lock);
    *pos = (int)lround(mot[m].pos) * msign(m);
    pthread_mutex_unlock(&sim_lock);
    return 0;
}

int hal_motor_reset_pos(motor_id_t m, int pos)
{
    if (m >= MOTOR_COUNT) return -1;
    pthread_mutex_lock(&sim_lock);
    double shift = pos * msign(m) - mot[m].pos;
    mot[m].pos += shift; mot[m].lo += shift; mot[m].hi += shift; mot[m].target += shift;
    pthread_mutex_unlock(&sim_lock);
    return 0;
}

bool hal_motor_is_running(motor_id_t m)
{
    if (m >= MOTOR_COUNT) return false;
    pthread_mutex_lock(&sim_lock);
    bool r = mot[m].mode != MODE_IDLE && fabs(mot[m].vel) > 2.0;
    if (mot[m].mode == MODE_TO_POS) r = true;
    pthread_mutex_unlock(&sim_lock);
    return r;
}

int hal_gyro_read(int *deg)
{
    pthread_mutex_lock(&sim_lock);
    double ccw = RAD2DEG(tth - DEG2RAD(FTH(START_THETA_DEG))) + SIM_GYRO_DRIFT_DPS * sim_time_s;
    pthread_mutex_unlock(&sim_lock);
    /* 2026-12-12: simulates the scale error of the real gyro "under-counting" (GYRO_SCALE in config.h corrects it) */
    *deg = (int)lround(-ccw / GYRO_SCALE);   /* EV3 native: clockwise positive */
    return 0;
}

int hal_gyro_recalibrate(void) { sleep_ms(200); return 0; }

int hal_us_read(int *mm)
{
    pthread_mutex_lock(&sim_lock);
    double c = cos(tth), s = sin(tth);
    double px = tx + US_OFFSET_MM * c, py = ty + US_OFFSET_MM * s;
    double best = 2550;
    if (c > 1e-6)  best = fmin(best, (FIELD_WIDTH_MM - px) / c);
    if (c < -1e-6) best = fmin(best, -px / c);
    if (s > 1e-6)  best = fmin(best, (FIELD_LENGTH_MM - py) / s);
    if (s < -1e-6) best = fmin(best, -py / s);
    for (int i = 0; i < SIM_N_OBJ; i++) {          /* game objects inside the beam */
        if (!obj[i].alive) continue;
        double dx = obj[i].x - px, dy = obj[i].y - py, d = hypot(dx, dy);
        double off = RAD2DEG(atan2(dy, dx) - tth);
        off = wrap_deg(off);
        /* object pressed against the sensor (when held): the real robot reads about 40–80 mm (measured 2026-12-12), not 0 */
        if (fabs(off) < SIM_US_BEAM_DEG) best = fmin(best, d > OBJ_RADIUS_MM + 5 ? d - OBJ_RADIUS_MM : 60.0);
    }
    pthread_mutex_unlock(&sim_lock);
    *mm = (int)clampd(best + (rand() % 11 - 5), 30, 2550);
    return 0;
}

int hal_color_read(int *color)
{
    pthread_mutex_lock(&sim_lock);
    double py = ty + COLOR_OFFSET_MM * sin(tth);
    pthread_mutex_unlock(&sim_lock);
    *color = fabs(py - MIDLINE_Y_MM) < 12.0 ? 1 : 6;   /* middle line black, everything else white */
    return 0;
}

int hal_touch_read(bool *pressed)
{
    pthread_mutex_lock(&sim_lock);
    /* 2026-12-12: the touch sensor is at the back; it is pressed when the middle of the rear touches a wall */
    double bx = tx - ROBOT_BACK_MM * cos(tth), by = ty - ROBOT_BACK_MM * sin(tth);
    *pressed = bx < 5.0 || bx > FIELD_WIDTH_MM - 5.0 || by < 5.0 || by > FIELD_LENGTH_MM - 5.0;
    pthread_mutex_unlock(&sim_lock);
    return 0;
}