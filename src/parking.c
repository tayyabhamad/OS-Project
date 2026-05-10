/* ──────────────────────────────────────────────────────────────────────────
 *  Parking Lot Management
 * ──────────────────────────────────────────────────────────────────────────
 *  Handles parking spot allocation, queue management, and synchronization
 *  using semaphores and mutexes.
 * ────────────────────────────────────────────────────────────────────────── */
#include <stdio.h>
#include "parking.h"
#include "utils.h"

ParkingLot parking_lots[2];

void init_parking_lots(void) {
    for (int i = 0; i < 2; i++) {
        parking_lots[i].intersection_id = (i == 0) ? INTER_F10 : INTER_F11;
        sem_init(&parking_lots[i].spots_sem, 0, PARKING_SPOTS);
        sem_init(&parking_lots[i].queue_sem, 0, PARKING_QUEUE_MAX);
        parking_lots[i].spots_taken  = 0;
        parking_lots[i].queue_length = 0;
        for(int s=0; s<PARKING_SPOTS; s++) parking_lots[i].spot_occupied[s] = 0;
        pthread_mutex_init(&parking_lots[i].display_mutex, NULL);
    }
}

ParkingLot* get_parking_lot(int intersection_id) {
    return (intersection_id == INTER_F10) ? &parking_lots[0] : &parking_lots[1];
}

int claim_parking_spot(ParkingLot* lot) {
    int claimed = -1;
    pthread_mutex_lock(&lot->display_mutex);
    for (int i = 0; i < PARKING_SPOTS; i++) {
        if (lot->spot_occupied[i] == 0) {
            lot->spot_occupied[i] = 1;
            claimed = i;
            break;
        }
    }
    pthread_mutex_unlock(&lot->display_mutex);
    return claimed;
}

void release_parking_spot(ParkingLot* lot, int spot_index) {
    if (spot_index >= 0 && spot_index < PARKING_SPOTS) {
        pthread_mutex_lock(&lot->display_mutex);
        lot->spot_occupied[spot_index] = 0;
        pthread_mutex_unlock(&lot->display_mutex);
    }
}
