/*
 * launcher.h — side striker (motor on Output D, mounted on the robot's LEFT side)
 *
 * The arm rests against a mechanical block 30 deg above horizontal (= home, position 0) and sweeps
 * LAUNCH_ANGLE_DEG toward the ground. It hits a game piece at ~2.5 cm height so that the piece slides
 * away like an ice-hockey puck. All that matters is the speed of the arm when it touches the piece:
 *
 *   - the sweep is driven OPEN LOOP at the requested duty (no speed controller ramp = fastest start);
 *   - the brake is applied LAUNCH_BRAKE_LEAD_DEG before the end of the sweep (the piece has already
 *     been hit by then), then the arm returns slowly to the home block and is held there.
 *
 * Positive motor direction = sweeping out (LAUNCHER_DIR in config.h fixes the sign).
 */
#ifndef LAUNCHER_H
#define LAUNCHER_H

int    launcher_init(void);                    /* find the home block gently, position 0, hold; 0 = OK */
int    launcher_strike(int power_pct);         /* sweep + brake + slow return; 0 = OK */
int    launcher_reload(void);                  /* slow return to home (called by launcher_strike) */
double launcher_last_peak_dps(void);           /* peak arm speed of the last strike, deg/s */
double launcher_tip_speed_mps(double peak_dps);/* arm tip speed for a given angular speed */
int    launcher_power_for_distance(double mm); /* power % that makes the piece slide about mm (LAUNCH_CAL_INIT table) */

#endif
