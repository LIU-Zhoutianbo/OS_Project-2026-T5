#include "launcher.h"
#include "hal.h"
#include "robot_state.h"
#include "config.h"
#include "common.h"

#include <stdlib.h>

#define MAX_SAMPLES 1200

static pthread_mutex_t launch_lock = PTHREAD_MUTEX_INITIALIZER;
static bool   ready;
static double last_peak_dps;

static double mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

/* Gentle homing: drive toward the block at low duty so that a wrong LAUNCHER_DIR or a jammed arm
 * cannot do damage, and give up if the arm travels too far without stalling. */
static int home_arm(void)
{
    int start = 0, last = 0;
    if (hal_motor_get_pos(MOTOR_LAUNCHER, &start) != 0) return -1;
    last = start;
    if (hal_motor_run_direct(MOTOR_LAUNCHER, -LAUNCH_HOME_DUTY_PCT) != 0) return -1;

    uint64_t t0 = now_ms(), moved_t = t0;
    int rc = -1;
    while (system_running() && !game_is_over()) {
        sleep_ms(15);
        int p;
        if (hal_motor_get_pos(MOTOR_LAUNCHER, &p) != 0) break;
        uint64_t now = now_ms();
        if (abs(p - last) > 1) { last = p; moved_t = now; }
        else if (now - t0 > 250 && now - moved_t > 180) { rc = 0; break; }       /* stalled on the block */
        if (abs(p - start) > LAUNCH_HOME_MAX_TRAVEL_DEG) {
            LOG("launcher", "homing: moved %d deg without finding the block - is LAUNCHER_DIR correct?", abs(p - start));
            break;
        }
        if (now - t0 > 4000) { LOG("launcher", "homing: timeout"); break; }
    }
    hal_motor_stop(MOTOR_LAUNCHER, STOP_BRAKE);
    return rc;
}

int launcher_init(void)
{
    if (!hal_motor_present(MOTOR_LAUNCHER)) { LOG("launcher", "motor not found"); return -1; }
    pthread_mutex_lock(&launch_lock);
    int rc = home_arm();
    if (rc == 0) {
        hal_motor_reset_pos(MOTOR_LAUNCHER, 0);
        /* the block is at 30 deg above horizontal, gravity pulls the arm away from it: hold just off the block */
        hal_motor_run_to_abs(MOTOR_LAUNCHER, LAUNCH_HOME_HOLD_DEG, LAUNCH_RETURN_SPEED, STOP_HOLD);
        sleep_ms(250);
        ready = true;
        LOG("launcher", "homed, position 0 = home block, sweep = %d deg", LAUNCH_ANGLE_DEG);
    } else {
        LOG("launcher", "homing failed");
    }
    pthread_mutex_unlock(&launch_lock);
    return rc;
}

int launcher_reload(void)
{
    if (!ready) return -1;
    pthread_mutex_lock(&launch_lock);
    int rc = hal_motor_run_to_abs(MOTOR_LAUNCHER, LAUNCH_HOME_HOLD_DEG, LAUNCH_RETURN_SPEED, STOP_HOLD);
    if (rc == 0) {
        uint64_t t0 = now_ms();
        int p = 1 << 20;
        while (system_running() && now_ms() - t0 < 3000) {
            sleep_ms(20);
            if (hal_motor_get_pos(MOTOR_LAUNCHER, &p) != 0) break;
            if (abs(p - LAUNCH_HOME_HOLD_DEG) <= 3) break;
        }
        if (abs(p - LAUNCH_HOME_HOLD_DEG) > 6) { LOG("launcher", "return: stopped at %d deg", p); rc = -1; }
    }
    pthread_mutex_unlock(&launch_lock);
    return rc;
}

/* Peak angular speed from a position log: use a >= 8 ms window to beat the 1-count quantisation. */
static double peak_speed(const double *t, const int *p, int n)
{
    double best = 0;
    for (int i = 1; i < n; i++) {
        int k = i - 1;
        while (k > 0 && t[i] - t[k] < 8.0) k--;
        if (t[i] - t[k] >= 8.0) {
            double v = (p[i] - p[k]) / (t[i] - t[k]) * 1000.0;
            if (v > best) best = v;
        }
    }
    return best;
}

int launcher_strike(int power_pct)
{
    if (!ready) return -1;
    power_pct = clampi(power_pct, LAUNCH_MIN_POWER_PCT, 100);
    const int brake_at = LAUNCH_ANGLE_DEG - LAUNCH_BRAKE_LEAD_DEG;

    static double ts[MAX_SAMPLES];
    static int    ps[MAX_SAMPLES];
    int n = 0, pos = 0, end_pos = 0;
    bool reached = false;

    pthread_mutex_lock(&launch_lock);
    /* leave the HOLD position first so the PID does not fight the open-loop duty */
    double t0 = mono_ms();
    int rc = hal_motor_run_direct(MOTOR_LAUNCHER, power_pct);
    while (rc == 0 && n < MAX_SAMPLES) {
        if (hal_motor_get_pos(MOTOR_LAUNCHER, &pos) != 0) break;
        ts[n] = mono_ms() - t0; ps[n] = pos; n++;
        if (pos >= brake_at) { reached = true; break; }
        if (ts[n - 1] > LAUNCH_STRIKE_TIMEOUT_MS || !system_running() || game_is_over()) break;
        sleep_ms(1);
    }
    hal_motor_stop(MOTOR_LAUNCHER, STOP_BRAKE);

    /* watch the arm come to rest (also measures the overshoot) */
    for (int i = 0, still = 0; i < 40 && n < MAX_SAMPLES; i++) {
        sleep_ms(8);
        int p;
        if (hal_motor_get_pos(MOTOR_LAUNCHER, &p) != 0) break;
        ts[n] = mono_ms() - t0; ps[n] = p; n++;
        still = (p == end_pos) ? still + 1 : 0;
        end_pos = p;
        if (still >= 3) break;
    }
    last_peak_dps = peak_speed(ts, ps, n);
    LOG("launcher", "strike %d%%: peak arm speed %.0f deg/s (tip %.2f m/s), braked at %d deg, rested at %d deg%s",
        power_pct, last_peak_dps, launcher_tip_speed_mps(last_peak_dps), pos, end_pos,
        reached ? "" : "  [WARNING: never reached the brake angle - check LAUNCHER_DIR / mechanics]");
    pthread_mutex_unlock(&launch_lock);

    launcher_reload();
    return (rc == 0 && reached) ? 0 : -1;
}

double launcher_last_peak_dps(void) { return last_peak_dps; }

double launcher_tip_speed_mps(double peak_dps)
{
    return DEG2RAD(peak_dps) * STRIKER_ARM_MM / 1000.0;
}

int launcher_power_for_distance(double mm)
{
    static const struct { double p, d; } cal[] = { LAUNCH_CAL_INIT };
    const int n = (int)(sizeof cal / sizeof cal[0]);
    if (mm <= cal[0].d) return clampi((int)cal[0].p, LAUNCH_MIN_POWER_PCT, 100);
    for (int i = 1; i < n; i++) {
        if (mm <= cal[i].d) {
            double f = (mm - cal[i - 1].d) / (cal[i].d - cal[i - 1].d);
            return clampi((int)lround(cal[i - 1].p + f * (cal[i].p - cal[i - 1].p)), LAUNCH_MIN_POWER_PCT, 100);
        }
    }
    return 100;   /* farther than anything measured: full power */
}
