#include "position.h"
#include "movement.h"
#include "robot_state.h"
#include "config.h"
#include "common.h"

#include <stdlib.h>

/* position 模組自己的資料，自己的 mutex（誰擁有資料，誰提供 lock） */
static pthread_mutex_t pos_lock = PTHREAD_MUTEX_INITIALIZER;
static pose_t pose;
static double heading_cont;   /* 融合後的連續航向 */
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
        if (!state_wait_sensors(seq, &s, 100)) continue;   /* 阻塞等待新資料，不佔 CPU */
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
        pose.theta = wrap_deg(heading_cont + heading_off);
        if (dt > 0) {
            pose.v     += 0.3 * (ds / dt - pose.v);       /* 簡單低通 */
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
    heading_off = theta_deg - heading_cont;   /* 只改偏移，heading_cont 保持連續 → 進行中的轉彎不受影響 */
    pose.theta = wrap_deg(theta_deg);
    pthread_mutex_unlock(&pos_lock);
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
/* 撞牆校正：車頭背對牆 → 慢速倒車直到輪子卡住 → 多推一下讓車尾貼平
 *          → 航向就是牆的法線方向，一個座標 = 牆 + ROBOT_BACK_MM          */
int position_align_wall(wall_t w)
{
    double face;          /* 背對牆時車頭的方向 */
    switch (w) {
    case WALL_SOUTH: face = 90.0;  break;
    case WALL_WEST:  face = 0.0;   break;
    case WALL_EAST:  face = 180.0; break;
    default: return -1;
    }
    if (move_turn_to(face, TURN_MAX_SPEED) != MOVE_OK) return -1;

    move_result_t r = move_until_stall(-200, 6000, 1500.0);
    if (r != MOVE_OK) {
        LOG("position", "wall align: no wall found (%s)", move_result_str(r));
        return -1;
    }
    /* 已貼牆，再輕推 300ms 讓兩輪都靠上 */
    drive_set(-120, -120);
    sleep_ms(300);
    drive_stop(STOP_BRAKE);
    sleep_ms(150);   /* 等陀螺儀穩定 */

    pose_t p;
    position_get(&p);
    switch (w) {
    case WALL_SOUTH: position_set(p.x, ROBOT_BACK_MM, face); break;
    case WALL_WEST:  position_set(ROBOT_BACK_MM, p.y, face); break;
    case WALL_EAST:  position_set(FIELD_WIDTH_MM - ROBOT_BACK_MM, p.y, face); break;
    }
    position_get(&p);
    LOG("position", "wall align done -> x=%.1f y=%.1f th=%.1f", p.x, p.y, p.theta);

    /* Leave the wall: when turning in place the rear corner sweeps a circle of radius
     * sqrt(BACK^2 + side^2). The striker side is wide (ROBOT_LEFT_MM), so use the wider side. */
    double side = fmax(ROBOT_LEFT_MM, ROBOT_RIGHT_MM);
    double clear = sqrt(ROBOT_BACK_MM * ROBOT_BACK_MM + side * side) - ROBOT_BACK_MM + 20.0;
    move_straight(clear, 200);
    return 0;
}

static int cmp_double(const void *a, const void *b)
{
    double d = *(const double *)a - *(const double *)b;
    return (d > 0) - (d < 0);
}

/* 超音波校正：車頭大致對齊 0/90/180/-90 時，用前方牆距修正 x 或 y。
 * 取 5 次讀值中位數去雜訊；與預期差超過 US_GATE_MM 就拒絕（可能是看到球或對手）。 */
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
        if (k++ % US_READ_EVERY) continue;          /* 超音波每 US_READ_EVERY 筆才更新一次 */
        if (s.us_mm > 0) samples[n++] = s.us_mm;
    }
    if (n < 3) return -1;
    qsort(samples, n, sizeof(double), cmp_double);
    double meas = samples[n / 2];

    pose_t p;
    position_get(&p);
    double th = p.theta, est, expected;
    char axis;
    if (fabs(wrap_deg(th - 0)) < AXIS_ALIGN_TOL_DEG) {           /* 朝東牆 */
        axis = 'x'; expected = FIELD_WIDTH_MM - (p.x + US_OFFSET_MM);
        est = FIELD_WIDTH_MM - US_OFFSET_MM - meas;
    } else if (fabs(wrap_deg(th - 180)) < AXIS_ALIGN_TOL_DEG) {  /* 朝西牆 */
        axis = 'x'; expected = p.x - US_OFFSET_MM;
        est = meas + US_OFFSET_MM;
    } else if (fabs(wrap_deg(th + 90)) < AXIS_ALIGN_TOL_DEG) {   /* 朝南牆（底線） */
        axis = 'y'; expected = p.y - US_OFFSET_MM;
        est = meas + US_OFFSET_MM;
    } else if (fabs(wrap_deg(th - 90)) < AXIS_ALIGN_TOL_DEG) {   /* 朝北：看到的是對方底線牆 */
        axis = 'y'; expected = FIELD_LENGTH_MM - (p.y + US_OFFSET_MM);
        est = FIELD_LENGTH_MM - US_OFFSET_MM - meas;
    } else {
        return -2;   /* 沒對齊座標軸 */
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
