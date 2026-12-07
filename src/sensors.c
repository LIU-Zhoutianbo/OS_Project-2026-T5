#include "sensors.h"
#include "hal.h"
#include "config.h"
#include "common.h"

#include <stdlib.h>

static pthread_t th;
static bool      started;

/* Gyro zero offset (raw sensor units, deg/s), measured at start-up while the robot is still.
 * Like taring a scale: without it a stationary robot "turns" a couple of degrees per second. */
static double   gyro_bias_dps;
static uint64_t gyro_bias_t0;

static void *sensor_thread(void *arg)
{
    (void)arg;
    sensor_snapshot_t s = { .us_mm = -1 };
    double prev_gyro = 0, rate_f = 0;
    uint64_t prev_t = 0;
    unsigned cycle = 0;
    struct timespec next;
    periodic_init(&next);

    while (system_running()) {
        s.t_ms = now_ms();

        int v;
        if (hal_motor_get_pos(MOTOR_LEFT, &v) == 0)  s.tacho_l = v;
        if (hal_motor_get_pos(MOTOR_RIGHT, &v) == 0) s.tacho_r = v;

        s.gyro_ok = hal_sensor_present(SENSOR_GYRO) && hal_gyro_read(&v) == 0;
        if (s.gyro_ok) {
            s.gyro_deg = GYRO_DIR * ((double)v - gyro_bias_dps * (double)(s.t_ms - gyro_bias_t0) / 1000.0);
            if (prev_t) {
                double dt = (s.t_ms - prev_t) / 1000.0;
                if (dt > 0) {
                    double raw_rate = (s.gyro_deg - prev_gyro) / dt;
                    rate_f += 0.2 * (raw_rate - rate_f);   /* 一階低通，GYRO-ANG 有 1° 量化 */
                }
            }
            prev_gyro = s.gyro_deg;
            prev_t = s.t_ms;
            s.gyro_rate_dps = rate_f;
        }

        /* 超音波更新率低，而且多顆超音波同時打會互相干擾，所以降頻讀 */
        if (cycle % US_READ_EVERY == 0) {
            s.us_ok = hal_sensor_present(SENSOR_US) && hal_us_read(&v) == 0;
            s.us_mm = (s.us_ok && v >= US_MIN_VALID_MM && v <= US_MAX_VALID_MM) ? v : -1;
        }

        s.color_ok = hal_sensor_present(SENSOR_COLOR) && hal_color_read(&v) == 0;
        if (s.color_ok) s.color = v;

        bool t;
        s.touch_ok = hal_sensor_present(SENSOR_TOUCH) && hal_touch_read(&t) == 0;
        if (s.touch_ok) s.touch = t;

        state_publish_sensors(&s);   /* mutex 保護 + cond broadcast */
        cycle++;
        periodic_wait(&next, SENSOR_PERIOD_MS);
    }
    return NULL;
}

/* Gyro start-up: re-zero up to 3 times until it stops moving, then measure the remaining
 * zero offset over GYRO_BIAS_MS and subtract it later. The robot must stay perfectly still. */
static void calibrate_gyro(void)
{
    gyro_bias_dps = 0;
    gyro_bias_t0 = now_ms();
    if (!hal_sensor_present(SENSOR_GYRO)) {
        LOG("sensors", "no gyro: heading will use encoders only");
        return;
    }
    bool settled = false;
    for (int i = 0; i < 3 && !settled; i++) {
        hal_gyro_recalibrate();
        int a, b;
        hal_gyro_read(&a);
        sleep_ms(1000);
        hal_gyro_read(&b);
        LOG("sensors", "gyro drift check #%d: %d deg/s", i + 1, b - a);
        if (abs(b - a) <= 1) settled = true;
    }
    if (!settled)
        LOG("sensors", "WARNING: gyro still drifting - keep robot still at power-up");

    int a, b;
    if (hal_gyro_read(&a) != 0) return;
    uint64_t t0 = now_ms();
    sleep_ms(GYRO_BIAS_MS);
    if (hal_gyro_read(&b) != 0) return;
    uint64_t t1 = now_ms();
    gyro_bias_dps = (double)(b - a) / ((double)(t1 - t0) / 1000.0);
    gyro_bias_t0 = t1;
    LOG("sensors", "gyro bias %.2f deg/s over %d ms (subtracted from now on)", gyro_bias_dps, (int)(t1 - t0));
}

int sensors_start(void)
{
    calibrate_gyro();
    /* 優先權：safety(60) > sensors(50) > position(45) > 主程式 */
    if (thread_start(&th, sensor_thread, NULL, 50, "sensors") != 0) return -1;
    started = true;
    /* 等第一筆資料進來 */
    sensor_snapshot_t s;
    state_wait_sensors(0, &s, 500);
    return 0;
}

void sensors_stop(void)
{
    if (!started) return;
    pthread_join(th, NULL);
    started = false;
}

void sensors_print(const sensor_snapshot_t *s)
{
    LOG("sensors", "tacho L=%6d R=%6d | gyro %s %7.1f deg (%6.1f dps) | us %s %6.0f mm | color %s %d | touch %s %d",
        s->tacho_l, s->tacho_r,
        s->gyro_ok ? "ok" : "--", s->gyro_deg, s->gyro_rate_dps,
        s->us_ok ? "ok" : "--", s->us_mm,
        s->color_ok ? "ok" : "--", s->color,
        s->touch_ok ? "ok" : "--", s->touch);
}
