/*
 * gripper.h — gripper (Output A)
 *
 * 2026-12-12: the gripper never gets stuck at the end of its travel, and forcing it fully closed bends the mechanism, so the angles are hard-coded in config.h:
 *   measured with "claws fully closed" = 0; fully open = GRIP_OPEN_POS; grab = GRIP_CLOSE_POS (not fully closed).
 *   Start position (2026-12-19): the claws are OPEN (GRIP_START_OPEN 1, the robot only fits the square start area with open claws); before the old rule was rest = GRIP_CLOSE_POS; before it ends, gripper_park() turns them back here.
 * Whether something is held: use the ultrasonic sensor (when the object is between the two claws, the ultrasonic reading is very close).
 */
#ifndef GRIPPER_H
#define GRIPPER_H

#include <stdbool.h>

int  gripper_init(void);       /* take the current position as the start position: OPEN if GRIP_START_OPEN (default), else GRIP_CLOSE_POS */
int  gripper_open(void);       /* release / open, turn to GRIP_OPEN_POS */
int  gripper_move_empty(bool open);   /* open / fully close the EMPTY claws, returns at once, the motor turns while the robot drives */
int  gripper_release(void);           /* put down: open part of the way, go on opening without waiting */
int  gripper_wait_empty(void);        /* wait until that move is finished; 0 = got there */
int  gripper_close(void);      /* grab, turn to GRIP_CLOSE_POS, then HOLD to keep the grip */
int  gripper_grab(void);       /* close + check with the ultrasonic; if nothing was grabbed it opens again and returns -1 */
bool gripper_has_ball(void);
void gripper_request_recal(const char *why);   /* 2026-12-20: re-zero the claws at the next open (they may have been knocked) */
bool gripper_is_closed(void); /* flag only, no waiting: claws closed (holding something, or at rest) */
void gripper_park(void);
int  gripper_us_median(void);  /* median of the next 5 new raw ultrasonic readings; returns -1 if it can't read */       /* before the program ends: turn back to the rest position GRIP_CLOSE_POS, so the assumption at the next start-up holds */

#endif