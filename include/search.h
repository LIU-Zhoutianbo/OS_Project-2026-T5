/*
 * search.h — find the game objects with the ultrasonic sensor (instead of fixed coordinates)
 *
 * search_find()     : go to an observation point, turn once in place to scan, return the nearest object
 *                     the first SEARCH_PHASE1_SCANS scans only use observation points on "the object side" (phase 1),
 *                     after that it zig-zags over our half and scans once every SEARCH_STEP_MM (phase 2)
 * search_approach() : drive to SEARCH_STANDOFF_MM in front of the object → scan again up close ±25° to correct → drive slowly into the claws
 * search_mark_failed: call it when a grab fails; after 2 failures at the same position it stops looking for that object
 * search_goto       : drive there while going around objects already seen (at the start, SEARCH_PRIOR_OBJECTS are used as known objects)
 *
 * Only called from the main program (strategy) thread. Sensor values are always read from the sensors thread's snapshot.
 */
#ifndef SEARCH_H
#define SEARCH_H

#include "movement.h"

typedef struct {
    double x, y;       /* estimated object centre (field coordinates, x already for our side) */
    double range_mm;   /* axle centre → object centre */
    double width_mm;   /* estimated width after removing the beam width */
    int    hits;       /* how many ultrasonic readings this stretch has */
} search_target_t;

int           search_find(search_target_t *out);     /* 0 = found; -1 = time up / program ending */
move_result_t search_approach(search_target_t *t);   /* MOVE_OK = object is in the claws; MOVE_ERROR = lost it */
move_result_t approach_confirm(double max_mm, bool *found);   /* drive forward, confirm the object with the ultrasonic, stop at the grab point */
void          search_forget(double x, double y);     /* the object there is gone (grabbed or not found): do not drive around it any more */
void          search_mark_failed(const search_target_t *t);
int           search_scan_count(void);

/* Same as move_goto, but if the straight path would hit "an object already seen", go around via one point first (so the object isn't knocked away) */
move_result_t search_goto(double x, double y, bool allow_reverse);

#endif