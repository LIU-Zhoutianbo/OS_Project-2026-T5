/*
 * sensors.h — sensor reading thread
 *
 * One thread reads all sensors and the two drive wheel tachos every SENSOR_PERIOD_MS (100 Hz),
 * packs them into a sensor_snapshot_t and writes it to the shared state (robot_state) under a mutex,
 * then broadcasts a condition variable to notify the position thread.
 * Other modules never read the hardware directly, only the snapshot → only one thread touches the sensors, so there is no contention.
 */
#ifndef SENSORS_H
#define SENSORS_H

#include "robot_state.h"

int  sensors_start(void);   /* first calibrate the gyro (the robot must stand still), then start the thread */
void sensors_stop(void);    /* join thread */
void sensors_print(const sensor_snapshot_t *s);

#endif