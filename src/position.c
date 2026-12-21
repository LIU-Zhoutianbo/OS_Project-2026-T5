#include "position.h"
#include "movement.h"
#include "gripper.h"
#include "robot_state.h"
#include "config.h"
#include "common.h"

#include <stdlib.h>

/* the position module's own data with its own mutex (whoever owns the data provides the lock) */
static pthread_mutex_t pos_lock = PTHREAD_MUTEX_INITIALIZER;
static pose_t pose;
static double since_wall;     /* mm driven (forward and backward) since the rear last touched a SIDE wall */
static double heading_cont;   /* continuous fused heading */
static double heading_off;    /* pose.theta = wrap(heading_cont + heading_off) */

static pthread_t th;
static bool started;

static void *position_thread(void *arg)
{
    (void)arg;
    sensor_snapshot_t s, prev;
    state_get_sensors(&prev);
    uint32_t seq = prev.seq;

    while (system_running()) {
        if (!state_wait_sensors(seq, &s, 100)) continue;   /* block waiting for new data, uses no CPU */
        seq = s.seq;

        double dl = (s.tacho_l - prev.tacho_l) * MM_PER_COUNT;
        double dr = (s.tacho_r - prev.tacho_r) * MM_PER_COUNT;
        double ds = (dl + dr) / 2.0;
        double dth_enc = RAD2DEG((dr - dl) / AXLE_TRACK_MM);
        double dth = dth_enc;
        if (s.gyro_ok && prev.gyro_ok) {
            double dth_gyro = s.gyro_deg - prev.gyro_deg;
            dth = GYRO_WEIGHT * dth_gyro + (1.0 - GYRO_WEIGHT) * dth_enc;
        }
        double dt = (s.t_ms - prev.t_ms) / 1000.0;

        pthread_mutex_lock(&pos_lock);
        double th_mid = DEG2RAD(pose.theta + dth / 2.0);
        pose.x += ds * cos(th_mid);
        pose.y += ds * sin(th_mid);
        heading_cont += dth;
        since_wall += fabs(ds);
        pose.theta = wrap_deg(heading_cont + heading_off);
        if (dt > 0) {
            pose.v     += 0.3 * (ds / dt - pose.v);       /* simple low-pass filter */
            pose.omega += 0.3 * (dth / dt - pose.omega);
        }
        pose.t_ms = s.t_ms;
        pthread_mutex_unlock(&pos_lock);

        prev = s;
    }
    return NULL;
}

int position_start(double x, double y, double theta_deg)
{
    position_set(x, y, theta_deg);
    if (thread_start(&th, position_thread, NULL, 45, "position") != 0) return -1;
    started = true;
    return 0;
}

void position_stop(void)
{
    if (!started) return;
    state_wake_all();
    pthread_join(th, NULL);
    started = false;
}

void position_get(pose_t *p)
{
    pthread_mutex_lock(&pos_lock);
    *p = pose;
    pthread_mutex_unlock(&pos_lock);
}

void position_set(double x, double y, double theta_deg)
{
    pthread_mutex_lock(&pos_lock);
    pose.x = x;
    pose.y = y;
    heading_off = theta_deg - heading_cont;   /* only change the offset, heading_cont stays continuous → a turn in progress is not affected */
    pose.theta = wrap_deg(theta_deg);
    pthread_mutex_unlock(&pos_lock);
}

double position_since_wall(void)
{
    pthread_mutex_lock(&pos_lock);
    double d = since_wall;
    pthread_mutex_unlock(&pos_lock);
    return d;
}

void position_correct_axis(char axis, double value, double gain)
{
    pthread_mutex_lock(&pos_lock);
    if (axis == 'x') pose.x += gain * (value - pose.x);
    else             pose.y += gain * (value - pose.y);
    pthread_mutex_unlock(&pos_lock);
}

double position_heading_cont(void)
{
    pthread_mutex_lock(&pos_lock);
    double h = heading_cont;
    pthread_mutex_unlock(&pos_lock);
    return h;
}

/* ------------------------------------------------------------------ */
/* Wall alignment: back facing the wall → reverse slowly until the wheels are stuck → push a bit more so the rear sits flat
 *          → the heading is the wall's normal direction, one coordinate = wall + ROBOT_BACK_MM          */
/* reverse until the rear touches wall w and correct the position; the robot stays against the wall */
int position_touch_wall(wall_t w)
{
    double face;          /* direction of the front when the back faces the wall */
    switch (w) {
    case WALL_SOUTH: face = 90.0;  break;
    case WALL_WEST:  face = 0.0;   break;
    case WALL_EAST:  face = 180.0; break;
    default: return -1;
    }

    /* 2026-12-12 measured: when the rear pushes against the wall the wheels slip on the floor and the tacho keeps counting → it never gets "stuck",
     * it spins until the timeout, and the odometry thinks the robot keeps reversing (tens of cm too many, then every coordinate is wrong → hits walls).
     * So reverse at most "the rear-to-wall distance from the current position + ALIGN_EXTRA_MM": normally the rear touches the wall long before,
     * the extra is only a little slipping; after reversing that far, assume it touches the wall (stopped = stuck, full distance reversed = also touching). */
    pose_t p0;
    position_get(&p0);
    double to_wall = w == WALL_SOUTH ? p0.y - ROBOT_BACK_MM
                   : w == WALL_WEST  ? p0.x - ROBOT_BACK_MM
                   :                   FIELD_WIDTH_MM - ROBOT_BACK_MM - p0.x;
    if (to_wall < 0) to_wall = 0;
    sensor_snapshot_t ts;
    state_get_sensors(&ts);
    bool use_touch = REAR_TOUCH && ts.touch_ok;   /* touch sensor at the rear: pressed = touching the wall */
    const double dir = wrap_deg(face - (use_touch ? REAR_TOUCH_TILT_DEG : 0.0));   /* front a bit to the right: sensor corner first */
    move_result_t r = MOVE_ERROR;
    for (int i = 0; i < 2 && r != MOVE_OK; i++) {
        r = move_turn_to(dir, TURN_MAX_SPEED);
        if (r == MOVE_ABORT_GAMEOVER || r == MOVE_ABORT_SAFETY) return -1;
        /* 2026-12-21: it gave up here without a word (3.6 deg off) and the robot never drove back to the wall: say so and try again */
        if (r != MOVE_OK) LOG("position", "wall align: turn -> %s", move_result_str(r));
    }
    pose_t pt;
    position_get(&pt);
    if (r != MOVE_OK && fabs(wrap_deg(pt.theta - dir)) > 10.0) return -1;   /* a few degrees off is fine, the wall turns the rear flat */
    const bool hold = gripper_is_closed();
    const double max_back = to_wall + (use_touch ? TOUCH_EXTRA_MM : ALIGN_EXTRA_MM);
    const int back_speed = hold ? -HOLD_WALL_SPEED : -200;
    const unsigned back_ms = 2000 + (unsigned)(max_back / (abs(back_speed) * MM_PER_COUNT) * 1000.0);
    r = use_touch ? move_until_touch(back_speed, back_ms, max_back)
                  : move_until_stall(back_speed, back_ms, max_back);
    if (r != MOVE_OK && r != MOVE_TIMEOUT) {
        LOG("position", "wall align: aborted (%s)", move_result_str(r));
        return -1;
    }
    if (r == MOVE_TIMEOUT)
        LOG("position", "wall align: backed %.0f mm, %s -- assume touching the wall",
            max_back, use_touch ? "rear touch sensor never pressed (check it)" : "no clean stall (wheels slipping?)");
    else
        LOG("position", "wall align: %s", use_touch ? "rear touch sensor pressed" : "stalled against the wall");
    /* touching the wall, push on so the other rear corner comes against it too (tilted: it is still ~15 mm away) */
    drive_set(hold ? -HOLD_WALL_PUSH : -150, hold ? -HOLD_WALL_PUSH : -150);
    sleep_ms(use_touch ? (hold ? 900 : 600) : 300);
    drive_stop(STOP_BRAKE);
    sleep_ms(150);   /* wait for the gyro to settle */

    pose_t p;
    position_get(&p);
    /* 2026-12-21: rear flat against the wall = heading exactly 'face'. If the push did not turn it flat, keep the gyro heading and
     * work out the distance from the corner that touches */
    double off = wrap_deg(p.theta - face), dist = ROBOT_BACK_MM, th_new = face;
    if (fabs(off) > REAR_TOUCH_TILT_DEG / 2.0) {
        dist = ROBOT_BACK_MM * cos(DEG2RAD(off)) + REAR_TOUCH_SIDE_MM * fabs(sin(DEG2RAD(off)));
        th_new = p.theta;
        LOG("position", "wall align: rear not flat (%+.1f deg), keep the gyro heading", off);
    }
    switch (w) {
    case WALL_SOUTH: position_set(p.x, dist, th_new); break;
    case WALL_WEST:  position_set(dist, p.y, th_new); break;
    case WALL_EAST:  position_set(FIELD_WIDTH_MM - dist, p.y, th_new); break;
    }
    pthread_mutex_lock(&pos_lock);
    if (w != WALL_SOUTH) since_wall = 0;   /* since_wall is about x: the back wall only corrects y */
    pthread_mutex_unlock(&pos_lock);
    position_get(&p);
    LOG("position", "wall align done -> x=%.1f y=%.1f th=%.1f (gyro said %+.1f deg from flat)", p.x, p.y, p.theta, off);
    return r == MOVE_OK ? 0 : 1;
}

int position_align_wall(wall_t w)
{
    if (position_touch_wall(w) < 0) return -1;
    /* move away from the wall: when turning in place the rear corner's turning radius = sqrt(BACK² + HALF_WIDTH²); it must be further from the wall than that to turn */
    double clear = sqrt(ROBOT_BACK_MM * ROBOT_BACK_MM + ROBOT_HALF_WIDTH_MM * ROBOT_HALF_WIDTH_MM)
                   - ROBOT_BACK_MM + 20.0;
    move_straight(clear, 200);
    return 0;
}

static int cmp_double(const void *a, const void *b)
{
    double d = *(const double *)a - *(const double *)b;
    return (d > 0) - (d < 0);
}

/* Ultrasonic correction: when the front is roughly aligned with 0/90/180/-90, use the distance to the wall in front to correct x or y.
 * Take the median of 5 readings to remove noise; reject if it differs from the expected value by more than US_GATE_MM (it may be seeing a ball or the opponent). */
int position_us_correct(double gain, double *applied_mm)
{
    double samples[5];
    int n = 0;
    uint32_t seq = 0;
    int k = 0;
    for (int i = 0; i < 80 && n < 5; i++) {
        sensor_snapshot_t s;
        if (!state_wait_sensors(seq, &s, 50)) continue;
        seq = s.seq;
        if (k++ % US_READ_EVERY) continue;          /* the ultrasonic only updates once every US_READ_EVERY snapshots */
        if (s.us_mm > 0) samples[n++] = s.us_mm;
    }
    if (n < 3) return -1;
    qsort(samples, n, sizeof(double), cmp_double);
    double meas = samples[n / 2];

    pose_t p;
    position_get(&p);
    double th = p.theta, est, expected;
    char axis;
    if (fabs(wrap_deg(th - 0)) < AXIS_ALIGN_TOL_DEG) {           /* facing the east wall */
        axis = 'x'; expected = FIELD_WIDTH_MM - (p.x + US_OFFSET_MM);
        est = FIELD_WIDTH_MM - US_OFFSET_MM - meas;
    } else if (fabs(wrap_deg(th - 180)) < AXIS_ALIGN_TOL_DEG) {  /* facing the west wall */
        axis = 'x'; expected = p.x - US_OFFSET_MM;
        est = meas + US_OFFSET_MM;
    } else if (fabs(wrap_deg(th + 90)) < AXIS_ALIGN_TOL_DEG) {   /* facing the south wall (back line) */
        axis = 'y'; expected = p.y - US_OFFSET_MM;
        est = meas + US_OFFSET_MM;
    } else if (fabs(wrap_deg(th - 90)) < AXIS_ALIGN_TOL_DEG) {   /* facing north: it sees the opponent's back wall */
        axis = 'y'; expected = FIELD_LENGTH_MM - (p.y + US_OFFSET_MM);
        est = FIELD_LENGTH_MM - US_OFFSET_MM - meas;
    } else {
        return -2;   /* not aligned with a coordinate axis */
    }
    if (fabs(meas - expected) > US_GATE_MM) {
        LOG("position", "US reject: measured %.0f, expected %.0f", meas, expected);
        return -3;
    }
    double cur = (axis == 'x') ? p.x : p.y;
    position_correct_axis(axis, est, gain);
    if (applied_mm) *applied_mm = gain * (est - cur);
    LOG("position", "US correct %c: %.1f -> %.1f (meas %.0f mm)", axis, cur, cur + gain * (est - cur), meas);
    return 0;
}