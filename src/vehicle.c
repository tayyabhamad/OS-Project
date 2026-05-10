/* ──────────────────────────────────────────────────────────────────────────
 *  Vehicle Simulation Logic
 * ──────────────────────────────────────────────────────────────────────────
 *  Handles vehicle movement, intersection synchronization, parking lot
 *  interactions, and event logging.
 * ────────────────────────────────────────────────────────────────────────── */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <time.h>
#include <errno.h>
#define _USE_MATH_DEFINES
#include <math.h>
#include <string.h>
#include <SDL2/SDL.h>
#include "vehicle.h"
#include "intersection.h"
#include "parking.h"
#include "controller.h"
#include "utils.h"

Vehicle         vehicles[MAX_VEHICLES];
pthread_mutex_t vehicles_mutex = PTHREAD_MUTEX_INITIALIZER;
int             vehicles_processed = 0;
static time_t   last_spawn_time[6] = {0}; /* 6 edges: F10_W, F11_E, F10_N, F10_S, F11_N, F11_S */
static pthread_mutex_t spawn_mutex = PTHREAD_MUTEX_INITIALIZER;

/* ──────────────────────────────────────────────────────────────────────────
 * Road geometry constants — must match renderer.c exactly.
 *
 *   Horizontal road centre y  : 336    (road band y: 288–384, width=96)
 *   F10 vertical road centre x: 336    (road band x: 288–384, width=96)
 *   F11 vertical road centre x: 1584   (road band x: 1536–1632, width=96)
 *
 *   Lane width = 48px (half the 96px road).
 *   Vehicles use a ±24px lane offset from road centre so they stay clearly
 *   within their lane and never leave the road band (24 < 48).
 * ────────────────────────────────────────────────────────────────────────── */
#define ROAD_Y       336.0f   /* horizontal road centre y                  */
#define F10_X        336.0f   /* F10 vertical road centre x                */
#define F11_X       1584.0f   /* F11 vertical road centre x                */
#define LANE_OFFSET   24.0f   /* exactly 25% of 96px road width from edge */

/* Parking lot driveway Y — must match renderer draw_procedural_parking(y=700) */
#define DRIVEWAY_Y   748.0f   /* driveway centre (700 + 48)                */

/* Vehicle safe-following distance. */
#define FOLLOW_DIST   95.0f   /* px — larger buffer for "Context-Aware" feel */
#define LATERAL_BAND  32.0f   /* px — strict lane discipline */

/* ──────────────────────────────────────────────────────────────────────────
 * Metadata Helpers
 * ────────────────────────────────────────────────────────────────────────── */

const char* type_name(VehicleType t) {
    switch (t) {
        case VEHICLE_AMBULANCE: return "AMBULANCE";
        case VEHICLE_FIRETRUCK: return "FIRETRUCK";
        case VEHICLE_BUS:       return "BUS";
        case VEHICLE_CAR:       return "CAR";
        case VEHICLE_BIKE:      return "BIKE";
        case VEHICLE_TRACTOR:   return "TRACTOR";
        default:                return "UNKNOWN";
    }
}

const char* type_emoji(VehicleType t) {
    switch (t) {
        case VEHICLE_AMBULANCE: return "🚑";
        case VEHICLE_FIRETRUCK: return "🚒";
        case VEHICLE_BUS:       return "🚌";
        case VEHICLE_CAR:       return "🚗";
        case VEHICLE_BIKE:      return "🚲";
        case VEHICLE_TRACTOR:   return "🚜";
        default:                return "🚗";
    }
}

const char* dir_name(int d) {
    switch (d) {
        case DIR_STRAIGHT: return "STRAIGHT";
        case DIR_LEFT:     return "LEFT";
        case DIR_RIGHT:    return "RIGHT";
        default:           return "?";
    }
}

static Intersection* get_intersection(int id) {
    return (id == INTER_F10) ? &intersections[0] : &intersections[1];
}

/* ──────────────────────────────────────────────────────────────────────────
 * Thread-safe position write
 * ────────────────────────────────────────────────────────────────────────── */
static void vset(Vehicle* v, float x, float y, float rot) {
    pthread_mutex_lock(&vehicles_mutex);
    v->x = x; v->y = y; v->rotation_deg = rot;
    pthread_mutex_unlock(&vehicles_mutex);
}

/* ──────────────────────────────────────────────────────────────────────────
 * Lane-aware following distance check.
 * Returns 1 if another vehicle is ahead in the same lane within FOLLOW_DIST.
 * ────────────────────────────────────────────────────────────────────────── */
static int is_car_ahead(Vehicle* v) {
    float rad = v->rotation_deg * ((float)M_PI / 180.0f);
    float hx  =  sinf(rad);
    float hy  = -cosf(rad);

    float follow_dist_sq = FOLLOW_DIST * FOLLOW_DIST;

    pthread_mutex_lock(&vehicles_mutex);
    int blocked = 0;
    for (int i = 0; i < total_vehicles && !blocked; i++) {
        Vehicle* o = &vehicles[i];
        if (o->id == v->id || o->state == STATE_DONE) continue;

        /* Vehicles manoeuvring inside the parking lot (STATE_PARKING or
         * STATE_PARKED) do not block each other.  Without this exemption,
         * a vehicle backing out of a spot (going west) and a vehicle pulling
         * into a spot (going east) on the same driveway row deadlock head-on
         * because both pass every lane-filter check (same axis / entry_side).
         * They move slowly in a managed lot so visual overlap is acceptable. */
        if ((v->state == STATE_PARKING || v->state == STATE_PARKED) &&
            (o->state == STATE_PARKING || o->state == STATE_PARKED)) {
            continue;
        }

        /* Emergency vehicles can bypass normal cars to reach the intersection immediately */
        if (v->priority == PRIORITY_EMERGENCY && o->priority != PRIORITY_EMERGENCY) {
            continue;
        }

        float dx = o->x - v->x;
        float dy = o->y - v->y;

        if (fabsf(dx) > FOLLOW_DIST || fabsf(dy) > FOLLOW_DIST) continue;

        /* Only check crossing vehicles across different lanes */
        if (o->state != STATE_CROSSING) {
            if (o->axis != v->axis || o->origin_intersection != v->origin_intersection) {
                continue;
            }
            if (v->axis == 1 && o->entry_side != v->entry_side) {
                continue;
            }
        }

        float dist_sq = dx * dx + dy * dy;
        if (dist_sq >= follow_dist_sq) continue;

        float lat = fabsf(dx * (-hy) + dy * hx);
        if (lat >= LATERAL_BAND) continue;

        float fwd = dx * hx + dy * hy;

        if (fwd > -15.0f && fwd < FOLLOW_DIST) {
            if (fwd < 1.0f && o->id > v->id) {
                continue;
            }
            blocked = 1;
        }
    }
    pthread_mutex_unlock(&vehicles_mutex);
    return blocked;
}

/* ──────────────────────────────────────────────────────────────────────────
 * Narrative History Helper
 * ────────────────────────────────────────────────────────────────────────── */
static void add_history(Vehicle* v, const char* msg) {
    if (v->history_len >= 500) return; /* safety */
    if (v->history_len == 0) {
        v->history_len = snprintf(v->history, 512, "%s", msg);
    } else {
        int n = snprintf(v->history + v->history_len, 512 - v->history_len, " -> %s", msg);
        if (n > 0) v->history_len += n;
    }
}

/* ──────────────────────────────────────────────────────────────────────────
 * Compute SDL rotation from movement direction.
 * SDL convention: 0=North(up), 90=East(right), 180=South(down), 270=West.
 * ────────────────────────────────────────────────────────────────────────── */
static float direction_rot(float sx, float sy, float tx, float ty) {
    float dx = tx - sx;
    float dy = ty - sy;
    if (fabsf(dx) < 0.5f && fabsf(dy) < 0.5f) return -1.0f;
    float deg = atan2f(dx, -dy) * (180.0f / (float)M_PI);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

/* ──────────────────────────────────────────────────────────────────────────
 * Animate vehicle from current pos to (tx,ty) over `ms` milliseconds.
 * Stops early if simulation_running becomes 0.
 * Waits (without advancing) if another vehicle is directly ahead.
 * ────────────────────────────────────────────────────────────────────────── */
static void move_to(Vehicle* v, float tx, float ty, float rot, int ms) {
    float move_rot = direction_rot(v->x, v->y, tx, ty);
    if (move_rot < 0.0f) move_rot = rot;

    pthread_mutex_lock(&vehicles_mutex);
    v->rotation_deg = move_rot;
    pthread_mutex_unlock(&vehicles_mutex);

    float sx = v->x, sy = v->y;
    Uint32 start_ticks = SDL_GetTicks();
    float duration_s = ms / 1000.0f;

    while (simulation_running) {
        Uint32 now = SDL_GetTicks();
        float elapsed_s = (now - start_ticks) / 1000.0f;
        
        if (elapsed_s >= duration_s) break;

        if (is_car_ahead(v)) {
            usleep(8000); /* Check frequently */
            /* Shift start_ticks so we don't lose progress while blocked */
            start_ticks = SDL_GetTicks() - (Uint32)(elapsed_s * 1000.0f);
            continue;
        }

        float t = elapsed_s / duration_s;
        pthread_mutex_lock(&vehicles_mutex);
        v->x = sx + (tx - sx) * t;
        v->y = sy + (ty - sy) * t;
        pthread_mutex_unlock(&vehicles_mutex);

        /* High-frequency update loop (sub-frame precision) */
        usleep(2000); 
    }

    /* Final snap to target */
    pthread_mutex_lock(&vehicles_mutex);
    v->x = tx; v->y = ty;
    pthread_mutex_unlock(&vehicles_mutex);
}

/* ──────────────────────────────────────────────────────────────────────────
 * Main vehicle thread
 * ────────────────────────────────────────────────────────────────────────── */
void* vehicle_thread(void* arg) {
    Vehicle* v = (Vehicle*)arg;
    unsigned int* seed = &v->seed;

    /* Capture arrival_time at thread creation */
    v->arrival_time = time(NULL);

    /* Staggered arrival */
    int start_delay_ms = (v->id - 1) * 300 + (int)(rand_r(seed) % 500);
    usleep(start_delay_ms * 1000);

    /* ── Axis and intersection geometry ─────────────────────────────────── */
    int is_f10 = (v->origin_intersection == INTER_F10);
    int is_ew  = (v->axis == 0);

    float ix = is_f10 ? F10_X : F11_X;

    /* ── Route geometry ─────────────────────────────────────────────────── */
    float start_x, start_y, wait_x, wait_y, exit_x, exit_y;
    float approach_rot, cross_rot;

    if (is_ew) {
        if (is_f10) {
            v->lane_offset = LANE_OFFSET;
            start_x = -100.0f;    start_y = ROAD_Y + v->lane_offset;
            wait_x  =  220.0f;    wait_y  = ROAD_Y + v->lane_offset;
            exit_x  = 2020.0f;   exit_y  = ROAD_Y + v->lane_offset;
            approach_rot = 90.0f;
        } else {
            v->lane_offset = -LANE_OFFSET;
            start_x = 2020.0f;   start_y = ROAD_Y + v->lane_offset;
            wait_x  = 1740.0f;   wait_y  = ROAD_Y + v->lane_offset;
            exit_x  = -100.0f;   exit_y  = ROAD_Y + v->lane_offset;
            approach_rot = 270.0f;
        }
        cross_rot = approach_rot;
    } else {
        if (v->entry_side == 0) {
            v->lane_offset = -LANE_OFFSET;
            start_x = ix + v->lane_offset;  start_y = -100.0f;
            wait_x  = ix + v->lane_offset;  wait_y  = ROAD_Y - 80.0f;
            exit_x  = ix + v->lane_offset;  exit_y  = 1200.0f;
            approach_rot = 180.0f;
        } else {
            v->lane_offset = LANE_OFFSET;
            start_x = ix + v->lane_offset;  start_y = 1200.0f;
            wait_x  = ix + v->lane_offset;  wait_y  = ROAD_Y + 80.0f;
            exit_x  = ix + v->lane_offset;  exit_y  = -100.0f;
            approach_rot = 0.0f;
        }
        cross_rot = approach_rot;
    }

    /* Far edge of the intersection box in the direction of travel.
     * Intersection box: x in [ix-48, ix+48], y in [ROAD_Y-48, ROAD_Y+48].
     * Landing here instead of the interior eliminates the visible "pause at
     * center" and ensures the vehicle never has to reverse direction. */
    float cross_dest_x, cross_dest_y;
    if (is_ew) {
        cross_dest_x = is_f10 ? (ix + 48.0f) : (ix - 48.0f);
        cross_dest_y = ROAD_Y + v->lane_offset;
    } else {
        cross_dest_x = ix + v->lane_offset;
        cross_dest_y = (v->entry_side == 0) ? (ROAD_Y + 48.0f) : (ROAD_Y - 48.0f);
    }

    /* ── STEP 1: spawn — wait for clear entry & time gap ── */
    int edge_idx = 0;
    if (is_ew) {
        edge_idx = is_f10 ? 0 : 1;
    } else {
        if (v->entry_side == 0) edge_idx = is_f10 ? 2 : 4;
        else                    edge_idx = is_f10 ? 3 : 5;
    }

    int spawned = 0;
    while (simulation_running && !spawned) {
        time_t now = time(NULL);
        pthread_mutex_lock(&spawn_mutex);
        if (difftime(now, last_spawn_time[edge_idx]) < 3.0) {
            pthread_mutex_unlock(&spawn_mutex);
            usleep(500000); continue;
        }

        pthread_mutex_lock(&vehicles_mutex);
        int entry_blocked = 0;
        for (int i = 0; i < total_vehicles; i++) {
            if (vehicles[i].id == v->id || vehicles[i].state == STATE_DONE) continue;
            float dx = vehicles[i].x - start_x;
            float dy = vehicles[i].y - start_y;
            if (dx*dx + dy*dy < 10000.0f) { entry_blocked = 1; break; }
        }
        pthread_mutex_unlock(&vehicles_mutex);

        if (!entry_blocked) {
            vset(v, start_x, start_y, approach_rot);
            last_spawn_time[edge_idx] = now;
            spawned = 1;
            add_history(v, "Arrived");
        }
        pthread_mutex_unlock(&spawn_mutex);
        if (!spawned) usleep(500000);
    }

    if (!simulation_running) return NULL;

    /* Log vehicle spawn with actual HH:MM:SS arrival timestamp */
    {
        char tbuf[16];
        struct tm* tm_info = localtime(&v->arrival_time);
        strftime(tbuf, sizeof(tbuf), "%H:%M:%S", tm_info);
        const char* origin_str;
        if (is_ew) {
            origin_str = is_f10 ? "West" : "East";
        } else {
            origin_str = (v->entry_side == 0) ? "North" : "South";
        }
        log_event("%s \033[1;37mID:%-2d\033[0m | %-9s | From: %s-F%d | Arrived: %s",
                  type_emoji(v->type), v->id, type_name(v->type),
                  origin_str, v->origin_intersection, tbuf);
    }

    /* ── Pre-intersection parking reservation (spec: reserve BEFORE entering) ──
     *
     * All non-emergency vehicles can attempt to park.
     * EW vehicles park by turning south at the vertical road after crossing.
     * NS southbound (entry_side=0) park naturally after crossing.
     * NS northbound (entry_side=1) excluded: parking is south of intersection
     * so they'd need a U-turn that causes visual conflicts.
     */
    ParkingLot* park_lot = NULL;
    int park_queue_reserved = 0;

    if (v->type != VEHICLE_AMBULANCE && v->type != VEHICLE_FIRETRUCK
            && (is_ew || v->entry_side == 0)) {
        v->wants_to_park = ((int)(rand_r(seed) % 100)) < 40;
        if (v->wants_to_park) {
            park_lot = get_parking_lot(v->origin_intersection);
            /* Reserve queue slot BEFORE approaching intersection */
            if (sem_trywait(&park_lot->queue_sem) == 0) {
                park_queue_reserved = 1;
                log_event("🅿️  \033[1;33mF%d\033[0m: Vehicle %d (%s) reserved queue slot",
                          v->origin_intersection, v->id, type_name(v->type));
                if (is_ew) {
                    cross_dest_x = ix - LANE_OFFSET;
                    v->destination = is_f10 ? DIR_RIGHT : DIR_LEFT;
                    add_history(v, "Req Park");
                } else {
                    v->destination = DIR_STRAIGHT;
                }
            } else {
                v->wants_to_park = 0;
                log_event("⚠️  \033[1;33mF%d\033[0m: Parking queue full, vehicle %d skipping",
                          v->origin_intersection, v->id);
            }
        }
    }

    /* ── STEP 2: approach wait point ── */
    move_to(v, wait_x, wait_y, approach_rot, 3500);

    /* ── STEP 3: Intersection Crossing ── */
    Intersection* inter = get_intersection(v->origin_intersection);
    v->state = STATE_WAITING;
    v->wait_start = time(NULL);
    int my_axis = is_ew ? 0 : 1;
    int my_dir  = v->destination;
    const char* inter_name = (v->origin_intersection == INTER_F10) ? "F10" : "F11";

    log_event("🛑 \033[1;36m%s\033[0m: Vehicle %d (%s) at stop line", inter_name, v->id, type_name(v->type));
    add_history(v, "At Light");

    if (v->priority == PRIORITY_EMERGENCY) {
        pthread_mutex_lock(&inter->mutex);
        inter->emergency_active = 1;
        inter->ns_light = LIGHT_EMERGENCY;
        inter->ew_light = LIGHT_EMERGENCY;
        pthread_cond_broadcast(&inter->light_changed);
        if (is_ew) {
            PipeMessage msg;
            memset(&msg, 0, sizeof(msg));
            msg.msg_type    = MSG_EMERGENCY;
            msg.vehicle_id  = v->id;
            msg.vehicle_type = (int)v->type;
            msg.from_inter  = v->origin_intersection;
            msg.to_inter    = is_f10 ? INTER_F11 : INTER_F10;
            msg.direction   = v->destination;
            int wfd = is_f10 ? pipe_f10_to_f11[1] : pipe_f11_to_f10[1];
            write(wfd, &msg, sizeof(PipeMessage));
            add_history(v, "Signal Remote");
        }
        log_event("🚨 \033[1;31m%s\033[0m: EMERGENCY OVERRIDE! Vehicle %d (%s) crossing now!",
                  inter_name, v->id, type_name(v->type));
        while (simulation_running) {
            int total_crossing = 0;
            for (int a = 0; a < 2; a++) for (int d = 0; d < 3; d++) total_crossing += inter->crossing[a][d];
            if (total_crossing == 0) break;
            pthread_cond_wait(&inter->light_changed, &inter->mutex);
        }
        v->state = STATE_CROSSING;
        add_history(v, "Override Cross");
        inter->crossing[my_axis][my_dir]++;
        pthread_mutex_unlock(&inter->mutex);
        move_to(v, cross_dest_x, cross_dest_y, cross_rot, 1000);
        pthread_mutex_lock(&inter->mutex);
        inter->crossing[my_axis][my_dir]--;
        inter->emergency_active = 0;
        inter->ns_light = LIGHT_RED; inter->ew_light = LIGHT_RED;
        pthread_cond_broadcast(&inter->light_changed);
        pthread_mutex_unlock(&inter->mutex);
    } else {
        if (v->priority == PRIORITY_BUS) {
            pthread_mutex_lock(&inter->mutex);
            inter->waiting_buses[my_axis]++;
            pthread_mutex_unlock(&inter->mutex);
        }
        pthread_mutex_lock(&inter->mutex);
        while (simulation_running) {
            if (difftime(time(NULL), v->wait_start) > DEADLOCK_TIMEOUT_S) {
                log_event("[DEADLOCK DETECTED] Vehicle #%d (%s) stuck at %s >%ds — forcing through",
                          v->id, type_name(v->type), inter_name, DEADLOCK_TIMEOUT_S);
                for (int a = 0; a < 2; a++) for (int d = 0; d < 3; d++) inter->crossing[a][d] = 0;
                inter->emergency_active = 0;
                pthread_cond_broadcast(&inter->light_changed);
                v->wait_start = time(NULL);
            }
            if (inter->emergency_active) { pthread_cond_wait(&inter->light_changed, &inter->mutex); continue; }
            LightState my_light = is_ew ? inter->ew_light : inter->ns_light;
            if (my_light != LIGHT_GREEN) { pthread_cond_wait(&inter->light_changed, &inter->mutex); continue; }
            if (v->priority == PRIORITY_NORMAL && inter->waiting_buses[my_axis] > 0) { pthread_cond_wait(&inter->light_changed, &inter->mutex); continue; }
            if (is_conflicting(inter, my_axis, my_dir)) { pthread_cond_wait(&inter->light_changed, &inter->mutex); continue; }
            break;
        }
        if (!simulation_running) {
            if (v->priority == PRIORITY_BUS) inter->waiting_buses[my_axis]--;
            pthread_mutex_unlock(&inter->mutex);
            if (park_queue_reserved) sem_post(&park_lot->queue_sem);
            v->state = STATE_DONE;
            return NULL;
        }
        v->state = STATE_CROSSING;
        add_history(v, "Green Cross");
        inter->crossing[my_axis][my_dir]++;
        if (v->priority == PRIORITY_BUS) inter->waiting_buses[my_axis]--;
        pthread_mutex_unlock(&inter->mutex);
        log_event("🟢 \033[1;32m%s\033[0m: Vehicle %d (%s) is crossing %s",
                  inter_name, v->id, type_name(v->type), dir_name(v->destination));
        move_to(v, cross_dest_x, cross_dest_y, cross_rot, 1000);
        pthread_mutex_lock(&inter->mutex);
        inter->crossing[my_axis][my_dir]--;
        pthread_cond_broadcast(&inter->light_changed);
        pthread_mutex_unlock(&inter->mutex);
    }

    /* ── STEP 4: Parking ─────────────────────────────────────────────────
     *
     * Queue slot was reserved BEFORE the intersection (spec requirement).
     * All non-emergency vehicle types (Car, Bike, Tractor, Bus) are eligible:
     *   - EW vehicles park by turning south off the horizontal road after
     *     crossing, driving south on the vertical road to the driveway.
     *   - NS southbound (entry_side=0) park naturally — they continue south
     *     past the intersection directly into the parking lot.
     *
     * Semaphore roles:
     *   queue_sem  : bounded admission (max PARKING_QUEUE_MAX vehicles reserved)
     *   spots_sem  : counts available parking spaces (max PARKING_SPOTS)
     * ────────────────────────────────────────────────────────────────────── */
    if (v->wants_to_park && park_queue_reserved) {
        ParkingLot* lot = park_lot;
        v->state = STATE_PARKING;

        /* Increment visual queue counter now that vehicle is at the lot */
        pthread_mutex_lock(&lot->display_mutex);
        lot->queue_length++;
        pthread_mutex_unlock(&lot->display_mutex);

        log_event("🅿️  \033[1;33mF%d\033[0m: Vehicle %d (%s) entered wait queue",
                  v->origin_intersection, v->id, type_name(v->type));
        add_history(v, "Wait Park");

        /* Move south along vertical road to parking driveway entrance */
        move_to(v, ix - LANE_OFFSET, DRIVEWAY_Y, 180.0f, 1200);

        /* Wait for a parking spot to become available */
        while (simulation_running) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 50000000; /* 50 ms timeout */
            if (ts.tv_nsec >= 1000000000) { ts.tv_sec++; ts.tv_nsec -= 1000000000; }
            if (sem_timedwait(&lot->spots_sem, &ts) == 0) break;
        }

        if (!simulation_running) {
            pthread_mutex_lock(&lot->display_mutex);
            lot->queue_length--;
            pthread_mutex_unlock(&lot->display_mutex);
            sem_post(&lot->queue_sem);
            v->state = STATE_DONE;
            return NULL;
        }

        /* Claim a specific spot in the bitmap */
        int my_spot = claim_parking_spot(lot);
        if (my_spot == -1) my_spot = 0;
        pthread_mutex_lock(&lot->display_mutex);
        lot->spots_taken++;
        pthread_mutex_unlock(&lot->display_mutex);

        log_event("✅ \033[1;33mF%d\033[0m: Vehicle %d parked in spot %d",
                  v->origin_intersection, v->id, my_spot);
        add_history(v, "Parked");

        /* Compute spot position.
         *
         * Renderer draw_procedural_parking geometry (matches exactly):
         *   F10: dw_x = v_x1 + rs/2 = 336 + 48 = 384
         *        spot centre x = 384 + 10 + col*80 + 40
         *   F11: dw_x = v_x2 - rs/2 - 420 = 1584 - 48 - 420 = 1116
         *        spot centre x = 1116 + 10 + col*80 + 40
         *   Row 0: spot_y = 700 - 130 + 65 = 635  (top row, north of driveway)
         *   Row 1: spot_y = 700 + 96 + 65 = 861   (bottom row, south of driveway)
         */
        int col = my_spot % 5;
        int row = my_spot / 5;
        float spot_x, spot_y, drive_rot, park_rot;

        if (is_f10) {
            spot_x    = 384.0f + 10.0f + (float)(col * 80) + 40.0f;
            drive_rot = 90.0f;   /* move east into driveway */
        } else {
            spot_x    = 1116.0f + 10.0f + (float)(col * 80) + 40.0f;
            drive_rot = 270.0f;  /* move west into driveway */
        }

        if (row == 0) {
            spot_y   = 635.0f;
            park_rot = 0.0f;    /* facing north in spot */
        } else {
            spot_y   = 861.0f;
            park_rot = 180.0f;  /* facing south in spot */
        }

        /* Drive into spot */
        move_to(v, spot_x, DRIVEWAY_Y, drive_rot, 1500);
        move_to(v, spot_x, spot_y,     park_rot,   1200);

        /* Stay parked for 2–5 seconds */
        v->state = STATE_PARKED;
        int park_ms = 2000 + (int)(rand_r(seed) % 3000);
        for (int tt = 0; tt < park_ms && simulation_running; tt += 50) usleep(50000);

        if (!simulation_running) {
            release_parking_spot(lot, my_spot);
            sem_post(&lot->spots_sem);
            pthread_mutex_lock(&lot->display_mutex);
            lot->spots_taken--;
            lot->queue_length--;
            pthread_mutex_unlock(&lot->display_mutex);
            sem_post(&lot->queue_sem);
            v->state = STATE_DONE;
            return NULL;
        }

        /* ── Exit parking spot ── */
        v->state = STATE_PARKING;
        float exit_spot_rot = (park_rot == 0.0f) ? 180.0f : 0.0f; /* reverse out */
        move_to(v, spot_x, DRIVEWAY_Y, exit_spot_rot, 1200);

        /* Return along driveway to the vertical road axis */
        float return_rot = (drive_rot == 90.0f) ? 270.0f : 90.0f;
        float return_x = is_ew ? (ix + LANE_OFFSET) : (ix - LANE_OFFSET);
        move_to(v, return_x, DRIVEWAY_Y, return_rot, 1500);

        /* Release spot resources */
        release_parking_spot(lot, my_spot);
        sem_post(&lot->spots_sem);
        pthread_mutex_lock(&lot->display_mutex);
        lot->spots_taken--;
        lot->queue_length--;
        pthread_mutex_unlock(&lot->display_mutex);
        sem_post(&lot->queue_sem);

        log_event("🚪 \033[1;33mF%d\033[0m: Vehicle %d left parking spot", v->origin_intersection, v->id);
        add_history(v, "Exit Park");

        /* ── Return to road and continue journey ── */
        if (is_ew) {
            /* Drive North along the Northbound lane until reaching the correct EW lane */
            move_to(v, return_x, exit_y, 0.0f, 1500);
            /* Turn and drive horizontally to map edge */
            move_to(v, exit_x, exit_y, cross_rot, 2500);
        } else {
            /* NS southbound: continue south along the correct lane to map edge */
            move_to(v, exit_x, exit_y, cross_rot, 2500);
        }

    } else {
        /* No parking — drive straight to exit */
        move_to(v, exit_x, exit_y, cross_rot, 2500);
    }

    /* ── STEP 5: done ── */
    if (v->priority == PRIORITY_EMERGENCY && is_ew) {
        int remote_idx = is_f10 ? 1 : 0;
        if (g_shared && g_shared->pending_ack[remote_idx]) {
            g_shared->pending_ack[remote_idx] = 0;
            PipeMessage clr;
            memset(&clr, 0, sizeof(clr));
            clr.msg_type   = MSG_CLEAR_ACK;
            clr.vehicle_id = v->id;
            clr.from_inter = v->origin_intersection;
            clr.to_inter   = is_f10 ? INTER_F11 : INTER_F10;
            int wfd = is_f10 ? pipe_f10_to_f11[1] : pipe_f11_to_f10[1];
            write(wfd, &clr, sizeof(PipeMessage));
            log_event("[PIPE F%d→F%d] ✅ Emergency vehicle has cleared the sector. F%d resuming normal traffic.",
                      clr.from_inter, clr.to_inter, clr.to_inter);
        }
    }

    pthread_mutex_lock(&vehicles_mutex);
    v->state = STATE_DONE;
    vehicles_processed++;
    pthread_mutex_unlock(&vehicles_mutex);

    log_event("🏁 \033[1;37mDONE\033[0m: Vehicle %d (%s) completed journey", v->id, type_name(v->type));
    add_history(v, "Done");
    return NULL;
}
