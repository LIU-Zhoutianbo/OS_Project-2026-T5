/* hal_ev3.c — real robot backend, uses ev3dev-c (https://github.com/in4lio/ev3dev-c) */
#include "hal.h"
#include "config.h"
#include "common.h"
#include "robot_state.h"

#include <stdlib.h>

#include "ev3.h"
#include "ev3_port.h"
#include "ev3_tacho.h"
#include "ev3_sensor.h"

/* ev3dev accesses the devices through sysfs; several threads reading/writing the same attribute file at the same time can disturb each other,
 * so the HAL uses one mutex to serialise all calls (each call takes about 0.1–1 ms). */
static pthread_mutex_t hal_lock = PTHREAD_MUTEX_INITIALIZER;

static uint8_t msn[MOTOR_COUNT];
static bool    mok[MOTOR_COUNT];
static int     mmax[MOTOR_COUNT];
static uint8_t ssn[SENSOR_COUNT];
static bool    sok[SENSOR_COUNT];

static const int  mdir[MOTOR_COUNT]  = { LEFT_DIR, RIGHT_DIR, GRIPPER_DIR, LAUNCHER_DIR };
static const char mport[MOTOR_COUNT] = { PORT_LEFT, PORT_RIGHT, PORT_GRIPPER, PORT_LAUNCHER };
static const char *mname[MOTOR_COUNT] = { "left", "right", "gripper", "launcher" };

static uint8_t out_port(char c) { return (uint8_t)(OUTPUT_A + (c - 'A')); }

static INX_T stop_inx(stop_mode_t m)
{
    return m == STOP_COAST ? TACHO_COAST : (m == STOP_HOLD ? TACHO_HOLD : TACHO_BRAKE);
}

const char *hal_backend_name(void) { return "ev3dev-c"; }

int hal_init(void)
{
    if (ev3_init() == -1) {
        LOG("hal", "ev3_init() failed — is this running on the brick?");
        return -1;
    }
    ev3_tacho_init();
    for (int m = 0; m < MOTOR_COUNT; m++) {
        mok[m] = ev3_search_tacho_plugged_in(out_port(mport[m]), EXT_PORT__NONE_, &msn[m], 0);
        if (!mok[m]) { LOG("hal", "motor %-8s (port %c): NOT FOUND", mname[m], mport[m]); continue; }
        set_tacho_command_inx(msn[m], TACHO_RESET);
        get_tacho_max_speed(msn[m], &mmax[m]);
        set_tacho_stop_action_inx(msn[m], TACHO_BRAKE);
        set_tacho_ramp_up_sp(msn[m], 0);
        set_tacho_ramp_down_sp(msn[m], 0);
        LOG("hal", "motor %-8s (port %c): ok, max speed %d", mname[m], mport[m], mmax[m]);
    }

    ev3_sensor_init();
    static const INX_T stype[SENSOR_COUNT] = { LEGO_EV3_GYRO, LEGO_EV3_US, LEGO_EV3_COLOR, LEGO_EV3_TOUCH };
    static char *smode[SENSOR_COUNT]       = { "GYRO-ANG", "US-DIST-CM", "COL-COLOR", NULL };
    static const char *sname[SENSOR_COUNT] = { "gyro", "ultrasonic", "color", "touch" };
    for (int s = 0; s < SENSOR_COUNT; s++) {
        sok[s] = ev3_search_sensor(stype[s], &ssn[s], 0);
        if (sok[s] && smode[s]) set_sensor_mode(ssn[s], smode[s]);
        LOG("hal", "sensor %-10s: %s", sname[s], sok[s] ? "ok" : "NOT FOUND");
    }

    if (!mok[MOTOR_LEFT] || !mok[MOTOR_RIGHT]) {
        LOG("hal", "drive motors missing, abort");
        return -1;
    }
    return 0;
}

void hal_shutdown(void)
{
    hal_stop_all(STOP_COAST);
    ev3_uninit();
}

bool hal_motor_present(motor_id_t m)  { return m < MOTOR_COUNT && mok[m]; }
bool hal_sensor_present(sensor_id_t s) { return s < SENSOR_COUNT && sok[s]; }
int  hal_motor_max_speed(motor_id_t m) { return hal_motor_present(m) ? mmax[m] : 0; }

int hal_motor_run_forever(motor_id_t m, int speed)
{
    if (!hal_motor_present(m) || game_is_over()) return -1;
    speed = clampi(speed * mdir[m], -mmax[m], mmax[m]);
    pthread_mutex_lock(&hal_lock);
    set_tacho_speed_sp(msn[m], speed);
    set_tacho_command_inx(msn[m], TACHO_RUN_FOREVER);
    pthread_mutex_unlock(&hal_lock);
    return 0;
}

int hal_motor_run_direct(motor_id_t m, int duty_pct)
{
    if (!hal_motor_present(m) || game_is_over()) return -1;
    duty_pct = clampi(duty_pct * mdir[m], -100, 100);
    pthread_mutex_lock(&hal_lock);
    set_tacho_duty_cycle_sp(msn[m], duty_pct);
    set_tacho_command_inx(msn[m], TACHO_RUN_DIRECT);
    pthread_mutex_unlock(&hal_lock);
    return 0;
}

int hal_motor_run_to_abs(motor_id_t m, int pos, int speed, stop_mode_t end)
{
    if (!hal_motor_present(m) || game_is_over()) return -1;
    speed = clampi(abs(speed), 0, mmax[m]);
    pthread_mutex_lock(&hal_lock);
    set_tacho_stop_action_inx(msn[m], stop_inx(end));
    set_tacho_speed_sp(msn[m], speed);
    set_tacho_position_sp(msn[m], pos * mdir[m]);
    set_tacho_command_inx(msn[m], TACHO_RUN_TO_ABS_POS);
    pthread_mutex_unlock(&hal_lock);
    return 0;
}

int hal_motor_stop(motor_id_t m, stop_mode_t mode)
{
    if (!hal_motor_present(m)) return -1;
    /* 2026-12-21: read back whether the motor really stopped, and send the stop again if not. In a test on field 2 the right wheel seems to have
     * run on for 3.5 s after the stop at the object (the robot turned about its left wheel while the claws closed) */
    for (int attempt = 0; attempt < 4; attempt++) {
        pthread_mutex_lock(&hal_lock);
        set_tacho_stop_action_inx(msn[m], stop_inx(mode));
        set_tacho_command_inx(msn[m], TACHO_STOP);
        pthread_mutex_unlock(&hal_lock);
        for (int k = 0; k < 3; k++) {                 /* the driver may need a few ms to report the new state */
            FLAGS_T st = 0;
            pthread_mutex_lock(&hal_lock);
            size_t n = get_tacho_state_flags(msn[m], &st);
            pthread_mutex_unlock(&hal_lock);
            if (n > 0 && !(st & TACHO_RUNNING)) {
                if (attempt > 0) LOG("hal", "motor %s: stopped after %d extra stop commands", mname[m], attempt);
                return 0;
            }
            sleep_ms(2);
        }
    }
    LOG("hal", "motor %s: still reports running after 4 stop commands", mname[m]);
    return -1;
}

void hal_stop_all(stop_mode_t mode)
{
    for (int m = 0; m < MOTOR_COUNT; m++) hal_motor_stop((motor_id_t)m, mode);
}

int hal_motor_get_pos(motor_id_t m, int *pos)
{
    if (!hal_motor_present(m)) return -1;
    int v;
    pthread_mutex_lock(&hal_lock);
    size_t n = get_tacho_position(msn[m], &v);
    pthread_mutex_unlock(&hal_lock);
    if (n == 0) return -1;
    *pos = v * mdir[m];
    return 0;
}

int hal_motor_reset_pos(motor_id_t m, int pos)
{
    if (!hal_motor_present(m)) return -1;
    pthread_mutex_lock(&hal_lock);
    set_tacho_position(msn[m], pos * mdir[m]);
    pthread_mutex_unlock(&hal_lock);
    return 0;
}

bool hal_motor_is_running(motor_id_t m)
{
    if (!hal_motor_present(m)) return false;
    FLAGS_T f = 0;
    pthread_mutex_lock(&hal_lock);
    get_tacho_state_flags(msn[m], &f);
    pthread_mutex_unlock(&hal_lock);
    return (f & TACHO_RUNNING) && !(f & TACHO_HOLDING);
}

static int read_sensor(sensor_id_t s, int *v)
{
    if (!sok[s]) return -1;
    pthread_mutex_lock(&hal_lock);
    size_t n = get_sensor_value(0, ssn[s], v);
    pthread_mutex_unlock(&hal_lock);
    return n ? 0 : -1;
}

int hal_gyro_read(int *deg) { return read_sensor(SENSOR_GYRO, deg); }

/* in US-DIST-CM mode the unit of value0 is 0.1 cm (decimals = 1), which is mm */
int hal_us_read(int *mm) { return read_sensor(SENSOR_US, mm); }

int hal_color_read(int *c) { return read_sensor(SENSOR_COLOR, c); }

int hal_touch_read(bool *p)
{
    int v;
    if (read_sensor(SENSOR_TOUCH, &v) != 0) return -1;
    *p = (v != 0);
    return 0;
}

/* Switching modes makes the EV3 gyro recalibrate its zero point and reset the angle to zero. The robot must be completely still. */
int hal_gyro_recalibrate(void)
{
    if (!sok[SENSOR_GYRO]) return -1;
    pthread_mutex_lock(&hal_lock);
    set_sensor_mode(ssn[SENSOR_GYRO], "GYRO-RATE");
    pthread_mutex_unlock(&hal_lock);
    sleep_ms(200);
    pthread_mutex_lock(&hal_lock);
    set_sensor_mode(ssn[SENSOR_GYRO], "GYRO-ANG");
    pthread_mutex_unlock(&hal_lock);
    sleep_ms(300);
    return 0;
}