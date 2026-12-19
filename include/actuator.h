/* actuator.h — small motor helpers shared by the gripper and the launcher arm */
#ifndef ACTUATOR_H
#define ACTUATOR_H

#include "hal.h"

/* Turn at a fixed speed until stuck (hits the mechanism's limit). Returns 0 = stuck, -1 = timeout / aborted */
int motor_run_until_stall(motor_id_t m, int speed, unsigned timeout_ms);
/* Wait for run_to_abs to finish (reached the position or stuck). Returns 0 = reached / stopped, -1 = timeout */
int motor_wait_done(motor_id_t m, int target, unsigned timeout_ms);

#endif