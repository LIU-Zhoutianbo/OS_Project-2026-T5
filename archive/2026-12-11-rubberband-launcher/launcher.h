/*
 * launcher.h — side golf club (large motor Output D + blocker + rubber band), rewritten 2026-12-11
 *
 * Mechanism: the club hangs on a free pivot on the left side of the robot, a rubber band pulls it forward, and there is a stop block at the vertical position.
 *       The motor turns a blocker always in the same direction: the blocker pushes the pin on the club → the club is pulled back;
 *       the pin slides off the tip of the blocker → the club is released, the rubber band snaps it back to vertical and it hits the object; the blocker keeps turning and comes round to push again.
 *
 * Motor angle: 0 = calibration point (the "back" of the blocker against the pin, the club resting on the stop block), forward turn = the direction the blocker pushes the club.
 *   LAUNCH_RELEASE_DEG     angle from the calibration point, turning forward, to "the first time the club is released" (measure with ./robot launchcal)
 *   ready angle hold       = RELEASE − LAUNCH_HOLD_MARGIN_DEG: the club is pulled back, the motor HOLDs
 *   every strike           turn to hold + 360: first release (strike), then go round once to pull it back again, stop at the ready position
 * The strike force only depends on the rubber band and "how far back it is pulled", not on the motor speed.
 */
#ifndef LAUNCHER_H
#define LAUNCHER_H

int launcher_init(void);             /* calibrate + pull the club to the ready position */
int launcher_fire(void);             /* strike once: release → go round once → pull back again */
int launcher_reload(void);           /* go back to the current ready position (e.g. after being knocked out of place) */
int launcher_shoot(void);            /* for the game: = launcher_fire(), the object must already be in front of the club */
int launcher_measure_release(void);  /* test command launchcal: after calibrating turn slowly forward, press ENTER the moment the club snaps, prints LAUNCH_RELEASE_DEG */

#endif