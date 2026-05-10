#ifndef INTERSECTION_H
#define INTERSECTION_H

#include <pthread.h>
#include "main.h"

typedef enum {
    LIGHT_RED = 0,
    LIGHT_GREEN,
    LIGHT_YELLOW,
    LIGHT_EMERGENCY
} LightState;

/*
 * Conflict table: conflict_table[axis][dir] lists which (axis,dir) pairs
 * cannot coexist in the intersection at the same time.
 *
 * Axis: 0 = EW (east-west),  1 = NS (north-south)
 * Dir:  0 = STRAIGHT,        1 = LEFT,    2 = RIGHT
 *
 * Encoding: conflict_table[my_axis][my_dir] is a bitmask of forbidden
 * (other_axis, other_dir) pairs, packed as (axis<<2 | dir).
 *
 * The actual check is done by is_conflicting() in intersection.c.
 */

typedef struct {
    int             id;
    LightState      ns_light;
    LightState      ew_light;
    int             emergency_active;

    /* Per-direction crossing counts (axis 0=EW, 1=NS; dir 0=STR,1=LEFT,2=RIGHT) */
    int             crossing[2][3];    /* crossing[axis][dir] */

    /* Bus priority: how many buses are currently waiting */
    int             waiting_buses[2]; /* [0]=EW, [1]=NS */

    pthread_mutex_t mutex;
    pthread_cond_t  light_changed;
} Intersection;

extern Intersection intersections[2];

void        init_intersections(void);
void*       traffic_light_thread(void* arg);
int is_conflicting(Intersection* inter, int my_axis, int my_dir);
const char* light_label(LightState s);

#endif
