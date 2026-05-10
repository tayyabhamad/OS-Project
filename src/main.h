#ifndef MAIN_H
#define MAIN_H

#include <pthread.h>
#include <semaphore.h>
#include <signal.h>
#include <sys/mman.h>
#include <time.h>

/* ── Simulation constants ──────────────────────────────────────────────── */
#define MAX_VEHICLES 100
#define PARKING_SPOTS 10
#define PARKING_QUEUE_MAX 5
#define GREEN_DURATION_MS 5000
#define YELLOW_DURATION_MS 1500
#define WINDOW_WIDTH 1920
#define WINDOW_HEIGHT 1080
#define TILE_SIZE 96

/* Deadlock watchdog: if a vehicle is STATE_WAITING for this many seconds,
 * report a deadlock and broadcast on all condition variables.           */
#define DEADLOCK_TIMEOUT_S 20

/* ── Pipe message types ────────────────────────────────────────────────── */
#define MSG_EMERGENCY 1
#define MSG_CLEAR_ACK 2
#define MSG_STATUS_UPDATE 3
#define MSG_SHUTDOWN 4

/* ── Vehicle states ────────────────────────────────────────────────────── */
#define STATE_WAITING 0
#define STATE_CROSSING 1
#define STATE_PARKING 2
#define STATE_PARKED 3
#define STATE_DONE 4

/* ── Turn direction (not axis of travel) ──────────────────────────────── */
#define DIR_STRAIGHT 0
#define DIR_LEFT 1
#define DIR_RIGHT 2

/* ── Intersection IDs ──────────────────────────────────────────────────── */
#define INTER_F10 10
#define INTER_F11 11

/* ── Priority levels ───────────────────────────────────────────────────── */
#define PRIORITY_EMERGENCY 3
#define PRIORITY_BUS 2
#define PRIORITY_NORMAL 1

/* ── Shared memory between parent and child controller processes ────────
 * Placed in mmap(MAP_SHARED|MAP_ANONYMOUS) before fork() so both parent
 * vehicle threads and child controllers can read/write it.              */
typedef struct {
  /* Set to 1 by child controller when it receives MSG_EMERGENCY.
   * The parent light thread polls this to activate emergency mode at the
   * remote intersection. Cleared to 0 by the child when it receives the
   * deferred MSG_CLEAR_ACK from the parent vehicle thread.             */
  volatile int emergency_flag[2]; /* [0]=F10  [1]=F11 */

  /* Set to 1 by child controller after receiving MSG_EMERGENCY, to tell
   * the parent vehicle thread to send the CLEAR:READY ACK once the
   * emergency vehicle has finished crossing.                           */
  volatile int pending_ack[2]; /* [0]=F10  [1]=F11 */
} SharedState;

extern volatile sig_atomic_t simulation_running;
extern int total_vehicles;
extern SharedState *g_shared; /* pointer to the shared-memory region */

#endif
