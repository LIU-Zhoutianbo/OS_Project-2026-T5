/*
 * movement.h — chassis movement
 *
 * All functions are blocking (the calling thread waits until the move is finished); the control loop runs every CONTROL_PERIOD_MS:
 *   move_straight : encoders measure the distance + trapezoidal speed profile + gyro heading hold (PD)
 *   move_turn     : turn in place, closed loop on the fused heading (mainly the gyro); uses the encoders automatically when there is no gyro
 *
 * Motor arbitration:
 *   Normally the main program (strategy) controls the wheels through drive_set().
 *   When the safety thread needs to take over it calls drive_override_begin(); after that every drive_set() is refused,
 *   and a move_* in progress returns MOVE_ABORT_SAFETY at the next control period.
 *   Checking the flag + writing to the motors are both done inside drive_lock, so there is no race condition where
 *   "safety has just stopped the robot and movement switches the motors on again".
 */
#ifndef MOVEMENT_H
#define MOVEMENT_H

#include <stdbool.h>
#include "hal.h"
#include "robot_state.h"

typedef enum {
    MOVE_OK = 0,
    MOVE_ABORT_SAFETY,     /* safety thread took over (close to the middle line) */
    MOVE_ABORT_GAMEOVER,   /* 3 minutes are up / program ending */
    MOVE_STALLED,          /* stuck (hit something) */
    MOVE_TIMEOUT,
    MOVE_ERROR,
    MOVE_BLOCKED           /* 2026-12-19: blocked for BLOCK_ESCAPE_MS, the robot already backed off the other way */
} move_result_t;

const char *move_result_str(move_result_t r);

/* Low level */
int  drive_set(int left, int right);       /* count/s, forward is positive; returns -1 when not allowed */
void drive_stop(stop_mode_t mode);
void drive_stand_watch(void);          /* safety: stop the wheels again if they turn although they were stopped */

/* High level (blocking) */
move_result_t move_straight(double mm, int max_speed);          /* mm < 0 = reverse */
typedef double (*straight_watch_fn)(double done_mm, const sensor_snapshot_t *s, void *ctx);
move_result_t move_straight_watch(double mm, int max_speed, straight_watch_fn watch, void *ctx);   /* watch may change the total distance while driving */
move_result_t move_straight_escape(double mm, int max_speed);   /* like move_straight, but keeps pushing; blocked > BLOCK_ESCAPE_MS → back off the other way, returns MOVE_BLOCKED */
move_result_t move_turn(double deg, int max_speed);             /* positive = counter-clockwise (turn left) */
move_result_t move_turn_fine(double abs_deg);                   /* after move_turn_to: stand still, check the heading, turn the last degrees slowly */
move_result_t move_turn_to(double abs_deg, int max_speed);      /* turn to an absolute angle on the field */
typedef struct { double len_mm, turn_deg; } curve_seg_t;          /* one piece of a curve: length and heading change (left positive) */
move_result_t move_curve(const curve_seg_t *seg, int n, int fast, double slow_from_mm, int slow);   /* forward through all pieces without stopping */
void move_set_hold_speed(int v);   /* top speed while an object is held (cube faster than cylinder) */
int  move_hold_speed(void);
move_result_t move_curve_back(const curve_seg_t *seg, int n, int speed);                           /* the same, reversing */
move_result_t move_goto(double x, double y, int speed, bool allow_reverse);
move_result_t move_back_off(double mm, int speed);   /* reverse mm, but never into a fence behind (shorter if there is no room) */
move_result_t move_until_stall(int speed, unsigned timeout_ms, double max_mm);  /* for hitting a wall: stuck = MOVE_OK */
move_result_t move_until_touch(int speed, unsigned timeout_ms, double max_mm);  /* for hitting a wall: rear touch sensor pressed = MOVE_OK */

/* For safety only */
void drive_override_begin(void);
void drive_override_force(int left, int right);
void drive_override_end(void);
bool drive_override_active(void);

#endif