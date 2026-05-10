#ifndef VEHICLE_H
#define VEHICLE_H

#include <pthread.h>
#include <time.h>
#include "main.h"

typedef enum {
    VEHICLE_AMBULANCE = 0,
    VEHICLE_FIRETRUCK,
    VEHICLE_BUS,
    VEHICLE_CAR,
    VEHICLE_BIKE,
    VEHICLE_TRACTOR
} VehicleType;

typedef struct {
    int         id;
    VehicleType type;
    int         origin_intersection;   /* INTER_F10 or INTER_F11           */
    int         axis;                  /* 0=EW (horizontal), 1=NS (vertical)*/
    int         destination;           /* DIR_STRAIGHT / LEFT / RIGHT       */
    int         priority;
    time_t      arrival_time;
    int         state;
    int         wants_to_park;
    int         entry_side;            /* 0=Standard, 1=Reverse side */

    /* Per-thread random seed (for rand_r — thread-safe) */
    unsigned int seed;

    /* Deadlock detection: when the vehicle entered STATE_WAITING */
    time_t      wait_start;

    /* Narrative Journey Tracking */
    char        history[512];
    int         history_len;

    /* Visual / movement */
    float       x, y;
    float       target_x, target_y;
    float       speed;
    int         color_index;
    float       rotation_deg;
    float       lane_offset;

    pthread_t   thread;
} Vehicle;

extern Vehicle vehicles[MAX_VEHICLES];
extern pthread_mutex_t vehicles_mutex;
extern int vehicles_processed;

void*       vehicle_thread(void* arg);
const char* type_name(VehicleType t);
const char* dir_name(int d);

#endif
