/*
 * objects.h — find game objects in real time with the front ultrasonic sensor (no stored coordinates)
 *
 * The robot turns in place while the ultrasonic sensor looks outwards. Every reading is compared with the
 * distance the fence ALONE would give from the current pose. A reading clearly shorter than that means
 * something stands in the way: an object. Neighbouring echoes are grouped into one object whose position
 * is computed from the robot pose and the bearing / range of the echoes.
 *
 * Limits: the sonar cannot tell a cube from a cylinder, and two objects closer than SCAN_CLUSTER_MM merge.
 */
#ifndef OBJECTS_H
#define OBJECTS_H

#include <stdbool.h>

typedef struct {
    double x, y;        /* estimated object centre, field frame, mm */
    double range;       /* sonar origin -> centre, mm */
    double bearing;     /* field angle from the robot to the object, deg */
    int    samples;
} detected_obj_t;

/* Sweep and detect. full_circle: turn up to 360 deg in the direction that keeps the robot clear of the fences.
 * Otherwise sweep +-half_deg around the current heading (both ways, so that sensor latency averages out) and
 * come back to the starting heading. Result sorted by range, nearest first. Returns the number found
 * (0 = nothing, -1 = aborted by safety / game over). */
int objects_scan(bool full_circle, double half_deg, detected_obj_t *out, int max_out);

/* Places that are NOT candidates: objects already delivered, the object we just parked in the centre. */
void objects_ignore_add(double x, double y, double radius_mm);
void objects_ignore_clear(void);

#endif
