/*
 * launcher.h — side golf club (Output D), changed back to the very first version on 2026-12-12: the motor swings the club directly
 *
 * (The rubber band + blocker version from 12-11 is no longer used; to get it back, look in the git history or the design documents before report/2026-12-11)
 *
 * Mechanism: the club is mounted directly on the motor shaft, on the left side of the robot.
 * Motor angle: 0 = ready position = club pulled all the way back (at start-up it turns slowly backwards until stuck to calibrate, or it is placed by hand when LAUNCH_AUTO_CAL = 0).
 *           Forward turn = swing forward. At LAUNCH_HIT_DEG the club is vertical and hits the object, at LAUNCH_ANGLE_DEG it brakes, then it turns slowly back to 0.
 * Force: club head speed ≈ motor angular speed × club length → make the club longer, use top speed (LAUNCH_POWER_PCT = 100), keep the battery fully charged.
 *       The further back it is pulled (the further the ready position is from vertical), the longer it has to speed up before hitting the object.
 */
#ifndef LAUNCHER_H
#define LAUNCHER_H

int launcher_init(void);             /* calibrate: ready position = 0 */
int launcher_fire(int power_pct);    /* swing once + pull back */
int launcher_reload(void);           /* pull back to the ready position */
int launcher_shoot(int power_pct);   /* for the game: the object must already be in front of the club head (parking spot 2), = launcher_fire() */

#endif