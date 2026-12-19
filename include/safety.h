/*
 * safety.h — two safety threads
 *
 * 1) midline thread (highest priority) checks every SAFETY_PERIOD_MS:
 *      - 2026-12-12: the rules only say "the axle centre must not cross the middle line", so it only looks at the estimated axle centre y (the claws may go over the line)
 *      - axle enters the slow-down zone (MIDLINE_AXLE_WARN_MM): reports a slow-down factor to movement (safety_speed_scale)
 *      - axle reaches the stop line (MIDLINE_AXLE_STOP_MM) and is still getting closer: takes over the motors → brakes → reverses MIDLINE_BACKOFF_MM away from the middle line
 *      - colour sensor (in front of the axle) sees the middle line → works back to the axle's y and corrects the odometry error
 *
 * 2) game timer thread: waits 3 minutes with pthread_cond_timedwait; when time is up it
 *      sets the game_over flag → takes over the motors → stops all motors. After that the HAL refuses every run command.
 */
#ifndef SAFETY_H
#define SAFETY_H

#include <stdbool.h>

int    safety_start(bool midline_enabled);
void   safety_stop(void);
double safety_speed_scale(int dir);   /* dir = +1 forward / -1 reverse, returns 0.25..1.0 */
int    safety_violation_count(void);

int  game_timer_start(int seconds);
void game_timer_stop(void);
int  game_time_left_ms(void);

#endif