/*
 * robot_state.h — state shared between threads
 *
 *  - the sensors thread is the only writer (producer) of sensor_snapshot_t
 *  - position / safety / movement are the readers (consumers)
 *  - one mutex protects the whole snapshot (the whole package is copied at once, so a reader always gets consistent data from the same moment)
 *  - a condition variable signals "new data is here", so the position thread doesn't need to busy wait
 *  - global flags (game over / program shutting down) use C11 atomics, so any thread can read them without a lock
 */
#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint64_t t_ms;
    uint32_t seq;            /* +1 on every update */
    int      tacho_l;        /* direction already applied, forward is positive */
    int      tacho_r;
    double   gyro_deg;       /* already converted to counter-clockwise positive, continuous (not wrapped) */
    double   gyro_rate_dps;  /* filtered angular speed */
    double   us_mm;          /* < 0 means invalid (too close and too far both count as invalid; used for position correction) */
    int      us_raw_mm;      /* raw ultrasonic reading, not filtered (used by the gripper to check if something is held: very close when the object is in the claws); < 0 = can't read */
    uint32_t us_seq;         /* +1 on every ultrasonic read (the ultrasonic is slower than the snapshot; use this to tell whether the reading is new) */
    int      color;
    bool     touch;
    bool     gyro_ok, us_ok, color_ok, touch_ok;
} sensor_snapshot_t;

void state_init(void);
void state_publish_sensors(const sensor_snapshot_t *s);
void state_get_sensors(sensor_snapshot_t *out);
/* wait until seq != last_seq or timeout; returns true if new data was received */
bool state_wait_sensors(uint32_t last_seq, sensor_snapshot_t *out, unsigned timeout_ms);
void state_wake_all(void);

/* ---- Global flags ---- */
bool system_running(void);          /* false = Ctrl-C / the program is about to end */
void system_request_shutdown(void); /* async-signal-safe, can be called from a signal handler */
bool game_is_over(void);            /* 3 minutes are up */
void game_set_over(void);

#endif