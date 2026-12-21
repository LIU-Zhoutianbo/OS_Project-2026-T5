/*
 * position.h — position estimate (x, y, θ)
 *
 * The position thread does one dead-reckoning step every time a new sensor snapshot arrives:
 *   distance ds ← average of the two wheel tacho increments (encoder odometry)
 *   turn dθ     ← GYRO_WEIGHT * dθ_gyro + (1-GYRO_WEIGHT) * dθ_encoder (the gyro corrects the heading)
 *   x += ds·cos(θ + dθ/2),  y += ds·sin(θ + dθ/2)
 *
 * The accumulated error is corrected again in two ways:
 *   position_align_wall()   reverse into a wall → the heading and one coordinate are "reset"
 *   position_us_correct()   when the front is aligned with a coordinate axis, measure the distance to the wall in front with the ultrasonic sensor to correct one coordinate
 * Also, when safety detects the middle line (colour sensor), it calls position_correct_axis() to correct y.
 */
#ifndef POSITION_H
#define POSITION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    double   x, y;        /* mm */
    double   theta;       /* deg, [-180, 180), counter-clockwise positive, 0 = +x */
    double   v;           /* mm/s, along the direction the front faces, negative when reversing */
    double   omega;       /* deg/s */
    uint64_t t_ms;
} pose_t;

typedef enum { WALL_SOUTH, WALL_WEST, WALL_EAST } wall_t;   /* the three walls of our half (the north side is the middle line) */

int    position_start(double x, double y, double theta_deg);
void   position_stop(void);
void   position_get(pose_t *p);
void   position_set(double x, double y, double theta_deg);
void   position_correct_axis(char axis, double value, double gain);   /* axis = 'x' / 'y' */
double position_heading_cont(void);   /* continuous (not wrapped) heading, used by movement for relative turn control */

double position_since_wall(void);     /* mm driven since the rear last touched a SIDE wall (or since the start) */
int  position_touch_wall(wall_t w);   /* reverse against the wall and correct the position, stay there; 0 = touch sensor pressed, 1 = not pressed (assumed), -1 = failed */
int position_align_wall(wall_t w);                    /* 0 = success */
int position_us_correct(double gain, double *applied_mm);

#endif