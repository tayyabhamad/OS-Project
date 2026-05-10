#ifndef PARKING_H
#define PARKING_H

#include <semaphore.h>
#include <pthread.h>
#include "main.h"

typedef struct {
    int             intersection_id;
    sem_t           spots_sem;
    sem_t           queue_sem;
    int             spots_taken;
    int             queue_length;
    int             spot_occupied[PARKING_SPOTS];
    pthread_mutex_t display_mutex;
} ParkingLot;

extern ParkingLot parking_lots[2];

void        init_parking_lots(void);
ParkingLot* get_parking_lot(int intersection_id);
int         claim_parking_spot(ParkingLot* lot);
void        release_parking_spot(ParkingLot* lot, int spot_index);

#endif
