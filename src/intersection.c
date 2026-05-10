#include <stdio.h>
#include <unistd.h>
#include "intersection.h"
#include "utils.h"

Intersection intersections[2];

/* ──────────────────────────────────────────────────────────────────────────
 * Conflict Table
 *
 * Defines which vehicle movements (axis, direction) conflict with others.
 * Axis: 0 = EW (East-West), 1 = NS (North-South)
 * Dir:  0 = STRAIGHT, 1 = LEFT, 2 = RIGHT
 * ────────────────────────────────────────────────────────────────────────── */
static const int conflict_table[2][3][2][3] = {
    /* axis=0 (EW) */
    {
        /* EW-STRAIGHT conflicts with: NS-LEFT */
        { {0,0,0}, {0,1,0} },
        /* EW-LEFT conflicts with: NS-STRAIGHT, NS-LEFT, NS-RIGHT */
        { {0,0,0}, {1,1,1} },
        /* EW-RIGHT conflicts with: NS-LEFT */
        { {0,0,0}, {0,1,0} },
    },
    /* axis=1 (NS) */
    {
        /* NS-STRAIGHT conflicts with: EW-LEFT */
        { {0,1,0}, {0,0,0} },
        /* NS-LEFT conflicts with: EW-STRAIGHT, EW-LEFT, EW-RIGHT */
        { {1,1,1}, {0,0,0} },
        /* NS-RIGHT conflicts with: EW-LEFT */
        { {0,1,0}, {0,0,0} },
    }
};

/*
 * Returns 1 if a vehicle with (my_axis, my_dir) conflicts with any vehicle
 * currently crossing. MUST be called with inter->mutex held.
 */
int is_conflicting(Intersection* inter, int my_axis, int my_dir) {
    for (int oaxis = 0; oaxis < 2; oaxis++) {
        for (int odir = 0; odir < 3; odir++) {
            if (inter->crossing[oaxis][odir] > 0) {
                if (conflict_table[my_axis][my_dir][oaxis][odir]) {
                    return 1;
                }
            }
        }
    }
    return 0;
}

void init_intersections(void) {
    for (int i = 0; i < 2; i++) {
        intersections[i].id               = (i == 0) ? INTER_F10 : INTER_F11;
        intersections[i].ns_light         = LIGHT_RED;
        intersections[i].ew_light         = LIGHT_GREEN;
        intersections[i].emergency_active = 0;
        intersections[i].waiting_buses[0] = 0;
        intersections[i].waiting_buses[1] = 0;
        for (int a = 0; a < 2; a++)
            for (int d = 0; d < 3; d++)
                intersections[i].crossing[a][d] = 0;
        pthread_mutex_init(&intersections[i].mutex, NULL);
        pthread_cond_init(&intersections[i].light_changed, NULL);
    }
}

void* traffic_light_thread(void* arg) {
    Intersection* inter = (Intersection*)arg;
    const char* fname = (inter->id == INTER_F10) ? "F10" : "F11";
    /* Index into g_shared arrays matching this intersection */
    int idx = (inter->id == INTER_F10) ? 0 : 1;
    /* Track whether WE activated emergency_active via the remote flag
     * so we don't accidentally clear it when a local vehicle set it.  */
    int remote_emrg_active = 0;

    while (simulation_running) {
        /* ── Bug 1 & 2 fix: Bridge shared-memory flag → intersection state ──
         * The child controller sets g_shared->emergency_flag[idx] when it
         * receives an MSG_EMERGENCY pipe message. We read it here (parent
         * process) and propagate it into inter->emergency_active so all
         * vehicle threads waiting at this intersection will pause.         */
        if (g_shared) {
            int rflag = g_shared->emergency_flag[idx];
            pthread_mutex_lock(&inter->mutex);
            if (rflag && !remote_emrg_active) {
                /* Remote emergency just arrived — activate and wake waiters */
                inter->emergency_active = 1;
                remote_emrg_active = 1;
                pthread_cond_broadcast(&inter->light_changed);
            } else if (!rflag && remote_emrg_active) {
                /* Remote emergency cleared (CLEAR_ACK received by child) */
                inter->emergency_active = 0;
                remote_emrg_active = 0;
                pthread_cond_broadcast(&inter->light_changed);
            }
            pthread_mutex_unlock(&inter->mutex);
        }

        pthread_mutex_lock(&inter->mutex);
        if (inter->emergency_active) {
            pthread_cond_broadcast(&inter->light_changed);
            pthread_mutex_unlock(&inter->mutex);
            usleep(200000);
            continue;
        }
        pthread_mutex_unlock(&inter->mutex);

        /* NS GREEN */
        pthread_mutex_lock(&inter->mutex);
        inter->ns_light = LIGHT_GREEN;
        inter->ew_light = LIGHT_RED;
        pthread_cond_broadcast(&inter->light_changed);
        pthread_mutex_unlock(&inter->mutex);
        log_event("[SIGNAL %s] Light changed to GREEN (North-South)", fname);
        for (int t = 0; t < GREEN_DURATION_MS && simulation_running; t += 50)
            usleep(50000);

        if (!simulation_running) break;

        /* NS YELLOW */
        pthread_mutex_lock(&inter->mutex);
        inter->ns_light = LIGHT_YELLOW;
        pthread_cond_broadcast(&inter->light_changed);
        pthread_mutex_unlock(&inter->mutex);
        for (int t = 0; t < YELLOW_DURATION_MS && simulation_running; t += 50)
            usleep(50000);

        if (!simulation_running) break;

        /* EW GREEN */
        pthread_mutex_lock(&inter->mutex);
        inter->ns_light = LIGHT_RED;
        inter->ew_light = LIGHT_GREEN;
        pthread_cond_broadcast(&inter->light_changed);
        pthread_mutex_unlock(&inter->mutex);
        log_event("[SIGNAL %s] Light changed to GREEN (East-West)", fname);
        for (int t = 0; t < GREEN_DURATION_MS && simulation_running; t += 50)
            usleep(50000);

        if (!simulation_running) break;

        /* EW YELLOW */
        pthread_mutex_lock(&inter->mutex);
        inter->ew_light = LIGHT_YELLOW;
        pthread_cond_broadcast(&inter->light_changed);
        pthread_mutex_unlock(&inter->mutex);
        for (int t = 0; t < YELLOW_DURATION_MS && simulation_running; t += 50)
            usleep(50000);
    }

    /* wake anyone still waiting */
    pthread_mutex_lock(&inter->mutex);
    pthread_cond_broadcast(&inter->light_changed);
    pthread_mutex_unlock(&inter->mutex);
    return NULL;
}


/* ──────────────────────────────────────────────────────────────────────────
 * Traffic Light Status Helpers
 * ────────────────────────────────────────────────────────────────────────── */

const char* light_name(LightState s) {
    switch (s) {
        case LIGHT_RED:       return "RED";
        case LIGHT_GREEN:     return "GREEN";
        case LIGHT_YELLOW:    return "YELLOW";
        case LIGHT_EMERGENCY: return "EMRG";
        default:              return "?";
    }
}

const char* light_label(LightState s) {
    switch (s) {
        case LIGHT_RED:       return "\033[1;31m🔴 RED\033[0m";
        case LIGHT_GREEN:     return "\033[1;32m🟢 GREEN\033[0m";
        case LIGHT_YELLOW:    return "\033[1;33m🟡 YELLOW\033[0m";
        case LIGHT_EMERGENCY: return "\033[1;35m🚨 EMRG\033[0m";
        default:              return "⚪ UNKNOWN";
    }
}
