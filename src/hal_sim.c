/*
 * hal_sim.c — 模擬後端（make SIM=1）
 *
 * 一個 1 kHz 的模擬 thread 負責：
 *   - 馬達一階速度響應、run-to-position、機構極限（夾爪/投射臂撞到底會停住）
 *   - 差速底盤運動學，右輪故意比左輪大 1.5%（模擬打滑/輪徑誤差，用來驗證陀螺儀修正）
 *   - 陀螺儀：真實航向 + 漂移 + 量化到 1°（跟 EV3 一樣）
 *   - 超音波：從感測器位置往前做 ray-cast 到四面牆
 *   - 顏色感測器：在中線上回傳黑色
 *   - 撞牆：車體不能穿牆，會被牆「推正」，驅動輪停轉 → 可測撞牆校正
 */
#include "hal.h"
#include "config.h"
#include "common.h"
#include "robot_state.h"
#include "outline.h"

#include <stdatomic.h>
#include <stdlib.h>

#define SIM_DT_MS      1
#define SIM_TAU_S      0.05     /* 馬達速度時間常數 */
#define SIM_MAX_SPEED  1050.0
#define SIM_RIGHT_SLIP 1.015
#define SIM_GYRO_DRIFT_DPS (0.3 / 60.0)

typedef enum { MODE_IDLE, MODE_FOREVER, MODE_TO_POS } sim_mode_t;

typedef struct {
    double     pos, vel, speed_sp, target;
    sim_mode_t mode;
    double     lo, hi;          /* 機構極限 */
} sim_motor_t;

static pthread_mutex_t sim_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_t       sim_th;
static atomic_bool    sim_run;
static sim_motor_t     mot[MOTOR_COUNT];
static double          tx, ty, tth;       /* 真實位姿：mm, mm, rad (CCW) */
static double          sim_time_s;

/* ---- game objects in the simulated world ----
 * Positions come from OUR_OBJECTS_INIT plus a deliberate error (the robot must NOT rely on them). An object
 * can be carried by the claw, and slides away when the striker hits it. */
typedef struct { double x, y, vx, vy; bool carried; } sim_obj_t;
static const double sim_obj_init[][2] = { OUR_OBJECTS_INIT_XY };
#define SIM_N_OBJ ((int)(sizeof sim_obj_init / sizeof sim_obj_init[0]))
static const double sim_obj_err[SIM_N_OBJ][2] = { {35, -30}, {-40, 25}, {30, 40}, {-30, -35}, {25, 30} };
static sim_obj_t sobj[SIM_N_OBJ];
#define SIM_OBJ_R          27.0
#define SIM_FRICTION       1280.0    /* mm/s^2, a puck-like slide: 1.6 m/s -> about 1 m */

const char *hal_backend_name(void) { return "simulator"; }
bool hal_motor_present(motor_id_t m)   { return m < MOTOR_COUNT; }
bool hal_sensor_present(sensor_id_t s) { return s < SENSOR_COUNT; }
int  hal_motor_max_speed(motor_id_t m) { (void)m; return (int)SIM_MAX_SPEED; }

/* Largest fence penetration of any outline vertex (> 0 means touching a fence) */
static double penetration(double x, double y, double th)
{
    double c = cos(th), s = sin(th), worst = 0;
    for (int i = 0; i < ROBOT_OUTLINE_N; i++) {
        double wx = x + ROBOT_OUTLINE[i][0] * c - ROBOT_OUTLINE[i][1] * s;
        double wy = y + ROBOT_OUTLINE[i][0] * s + ROBOT_OUTLINE[i][1] * c;
        worst = fmax(worst, fmax(-wx, wx - FIELD_WIDTH_MM));
        worst = fmax(worst, fmax(-wy, wy - FIELD_LENGTH_MM));
    }
    return worst;
}

/* robot frame (fore, left) of a world point */
static void to_robot(double x, double y, double *f, double *l)
{
    double dx = x - tx, dy = y - ty, c = cos(tth), s = sin(tth);
    *f = dx * c + dy * s;
    *l = -dx * s + dy * c;
}

/* index of an object sitting between the claw prongs, or -1 (caller holds sim_lock) */
static int obj_in_claw(void)
{
    for (int i = 0; i < SIM_N_OBJ; i++) {
        double f, l;
        to_robot(sobj[i].x, sobj[i].y, &f, &l);
        if (fabs(f - HOLD_OBJ_AHEAD_MM) < 45.0 && fabs(l) < 45.0) return i;
    }
    return -1;
}

static void step_objects(double dt)
{
    /* the claw: closed on an object -> it is carried; open again -> released where it is */
    sim_motor_t *g = &mot[MOTOR_GRIPPER];
    double closed_frac = (g->pos - g->lo) / (double)GRIP_CLOSE_DEG;
    int in_claw = obj_in_claw();
    for (int i = 0; i < SIM_N_OBJ; i++) {
        sim_obj_t *o = &sobj[i];
        if (!o->carried && i == in_claw && closed_frac > 0.5) o->carried = true;
        if (o->carried && closed_frac < 0.3) o->carried = false;
        if (o->carried) {
            o->x = tx + HOLD_OBJ_AHEAD_MM * cos(tth); o->y = ty + HOLD_OBJ_AHEAD_MM * sin(tth);
            o->vx = o->vy = 0;
            continue;
        }
        /* striker: arm moving fast through the contact zone -> the object leaves at the arm tip speed */
        sim_motor_t *l = &mot[MOTOR_LAUNCHER];
        double sp = hypot(o->vx, o->vy);
        if (sp < 1.0 && fabs(l->vel) > 250.0 && l->pos - l->lo >= 30.0 && l->pos - l->lo < 60.0) {   /* arm passes the horizontal */
            double f, lat;
            to_robot(o->x, o->y, &f, &lat);
            if (fabs(f - STRIKER_PLANE_FORE_MM) < 45.0 && lat > STRIKER_CONTACT_LEFT_MM - 10.0 &&
                lat < STRIKER_CONTACT_LEFT_MM + 2 * OBJ_HALF_MM + 10.0) {
                double tip = fabs(l->vel) * M_PI / 180.0 * STRIKER_ARM_MM;     /* mm/s */
                o->vx = -sin(tth) * tip; o->vy = cos(tth) * tip;
            }
        }
        sp = hypot(o->vx, o->vy);
        if (sp > 1.0) {
            double ns = fmax(0.0, sp - SIM_FRICTION * dt);
            o->vx *= ns / sp; o->vy *= ns / sp;
            o->x += o->vx * dt; o->y += o->vy * dt;
            if (o->x < OBJ_HALF_MM || o->x > FIELD_WIDTH_MM - OBJ_HALF_MM ||
                o->y < OBJ_HALF_MM || o->y > FIELD_LENGTH_MM - OBJ_HALF_MM) {
                o->x = clampd(o->x, OBJ_HALF_MM, FIELD_WIDTH_MM - OBJ_HALF_MM);
                o->y = clampd(o->y, OBJ_HALF_MM, FIELD_LENGTH_MM - OBJ_HALF_MM);
                o->vx = o->vy = 0;
            }
        } else o->vx = o->vy = 0;
    }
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

        /* 夾爪 / 投射臂：機構極限 */
        mot[MOTOR_GRIPPER].hi = mot[MOTOR_GRIPPER].lo + (obj_in_claw() >= 0 ? GRIP_CLOSE_DEG * 0.8 : GRIP_CLOSE_DEG + 10.0);
        for (int i = MOTOR_GRIPPER; i <= MOTOR_LAUNCHER; i++) {
            sim_motor_t *m = &mot[i];
            double np = m->pos + m->vel * dt;
            if (np < m->lo || np > m->hi) { np = clampd(np, m->lo, m->hi); m->vel = 0; }
            m->pos = np;
        }

        step_objects(dt);

        /* 底盤 */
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
            /* 撞牆：輪子停轉，車體被牆推向與牆垂直 */
            double sq = round(tth / (M_PI / 2)) * (M_PI / 2);
            double cand = tth + clampd(sq - tth, -DEG2RAD(40) * dt, DEG2RAD(40) * dt);
            if (fabs(v) > 1 && penetration(tx, ty, cand) <= fmax(pen_now, 0.0) + 0.05) tth = cand;
            mot[MOTOR_LEFT].vel *= 0.5;
            mot[MOTOR_RIGHT].vel *= 0.5;
        }
        pthread_mutex_unlock(&sim_lock);
        periodic_wait(&next, SIM_DT_MS);
    }
    return NULL;
}

int hal_init(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) mot[i] = (sim_motor_t){ .lo = -1e9, .hi = 1e9 };
    /* 夾爪：開機時在半開的位置；極限 [-40, -40 + GRIP_CLOSE_DEG*0.8]（夾到球會提早停住） */
    mot[MOTOR_GRIPPER].pos = 0;
    mot[MOTOR_GRIPPER].lo = -40;
    mot[MOTOR_GRIPPER].hi = -40 + GRIP_CLOSE_DEG * 0.8;
    /* striker: block (home) at -20 relative to the start reading, travel a bit past the sweep end */
    mot[MOTOR_LAUNCHER].pos = 10;
    mot[MOTOR_LAUNCHER].lo = -20;
    mot[MOTOR_LAUNCHER].hi = -20 + LAUNCH_ANGLE_DEG + 40;
    tx = START_X_MM; ty = START_Y_MM; tth = DEG2RAD(START_THETA_DEG);
    for (int i = 0; i < SIM_N_OBJ; i++)
        sobj[i] = (sim_obj_t){ sim_obj_init[i][0] + sim_obj_err[i][0], sim_obj_init[i][1] + sim_obj_err[i][1], 0, 0, false };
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
    for (int i = 0; i < SIM_N_OBJ; i++)
        LOG("sim", "object %d finally at (%.0f, %.0f)%s", i, sobj[i].x, sobj[i].y, sobj[i].carried ? " [in the claw]" : "");
    pthread_mutex_unlock(&sim_lock);
}

int hal_motor_run_forever(motor_id_t m, int speed)
{
    if (m >= MOTOR_COUNT || game_is_over()) return -1;
    pthread_mutex_lock(&sim_lock);
    mot[m].mode = MODE_FOREVER;
    mot[m].speed_sp = clampd(speed, -SIM_MAX_SPEED, SIM_MAX_SPEED);
    pthread_mutex_unlock(&sim_lock);
    return 0;
}

int hal_motor_run_direct(motor_id_t m, int duty_pct)
{
    if (m >= MOTOR_COUNT || game_is_over()) return -1;
    pthread_mutex_lock(&sim_lock);
    mot[m].mode = MODE_FOREVER;
    mot[m].speed_sp = clampd(duty_pct, -100, 100) / 100.0 * SIM_MAX_SPEED;
    pthread_mutex_unlock(&sim_lock);
    return 0;
}

int hal_motor_run_to_abs(motor_id_t m, int pos, int speed, stop_mode_t end)
{
    (void)end;
    if (m >= MOTOR_COUNT || game_is_over()) return -1;
    pthread_mutex_lock(&sim_lock);
    mot[m].mode = MODE_TO_POS;
    mot[m].target = pos;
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
    *pos = (int)lround(mot[m].pos);
    pthread_mutex_unlock(&sim_lock);
    return 0;
}

int hal_motor_reset_pos(motor_id_t m, int pos)
{
    if (m >= MOTOR_COUNT) return -1;
    pthread_mutex_lock(&sim_lock);
    double shift = pos - mot[m].pos;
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
    double ccw = RAD2DEG(tth - DEG2RAD(START_THETA_DEG)) + SIM_GYRO_DRIFT_DPS * sim_time_s;
    pthread_mutex_unlock(&sim_lock);
    *deg = (int)lround(-ccw);   /* EV3 原生：順時針為正 */
    return 0;
}

int hal_gyro_recalibrate(void) { sleep_ms(200); return 0; }

/* distance along one ray to the first of: fence, object (circle) */
static double sim_ray(double ox, double oy, double ang)
{
    double c = cos(ang), s = sin(ang), best = 1e9;
    if (c >  1e-9) best = fmin(best, (FIELD_WIDTH_MM  - ox) /  c);
    if (c < -1e-9) best = fmin(best, -ox / c);
    if (s >  1e-9) best = fmin(best, (FIELD_LENGTH_MM - oy) /  s);
    if (s < -1e-9) best = fmin(best, -oy / s);
    for (int i = 0; i < SIM_N_OBJ; i++) {
        double dx = sobj[i].x - ox, dy = sobj[i].y - oy;
        double t = dx * c + dy * s;
        if (t <= 0) continue;
        double perp2 = dx * dx + dy * dy - t * t;
        if (perp2 > SIM_OBJ_R * SIM_OBJ_R) continue;
        best = fmin(best, t - sqrt(SIM_OBJ_R * SIM_OBJ_R - perp2));
    }
    return best;
}

/* the sonar beam is a cone: the nearest echo inside it is what the sensor reports */
int hal_us_read(int *mm)
{
    pthread_mutex_lock(&sim_lock);
    double px = tx + US_OFFSET_MM * cos(tth), py = ty + US_OFFSET_MM * sin(tth);
    double best = 2550;
    for (int k = -2; k <= 2; k++) best = fmin(best, sim_ray(px, py, tth + DEG2RAD(k * US_CONE_HALF_DEG / 2.0)));
    pthread_mutex_unlock(&sim_lock);
    *mm = (int)clampd(best + (rand() % 11 - 5), 30, 2550);
    return 0;
}

int hal_color_read(int *color)
{
    pthread_mutex_lock(&sim_lock);
    double py = ty + COLOR_OFFSET_MM * sin(tth);
    pthread_mutex_unlock(&sim_lock);
    *color = fabs(py - MIDLINE_Y_MM) < 12.0 ? 1 : 6;   /* 中線黑、其他白 */
    return 0;
}

/* The touch sensor is the rear bumper: pressed when the rear-centre point touches a fence */
int hal_touch_read(bool *pressed)
{
    pthread_mutex_lock(&sim_lock);
    double rx = tx - ROBOT_BACK_MM * cos(tth), ry = ty - ROBOT_BACK_MM * sin(tth);
    pthread_mutex_unlock(&sim_lock);
    *pressed = rx <= 3.0 || rx >= FIELD_WIDTH_MM - 3.0 || ry <= 3.0 || ry >= FIELD_LENGTH_MM - 3.0;
    return 0;
}
