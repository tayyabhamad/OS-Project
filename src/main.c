/* ──────────────────────────────────────────────────────────────────────────
 *  F10/F11 Traffic Intersection Simulation — Main Entry Point
 * ──────────────────────────────────────────────────────────────────────────
 *  This file orchestrates the simulation, manages shared resources, spawns
 *  controller processes, and handles the primary SDL rendering loop.
 * ────────────────────────────────────────────────────────────────────────── */
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <SDL2/SDL.h>
#include <SDL2/SDL_image.h>
#include <SDL2/SDL_ttf.h>

#include "controller.h"
#include "intersection.h"
#include "main.h"
#include "parking.h"
#include "renderer.h"
#include "utils.h"
#include "vehicle.h"

volatile sig_atomic_t simulation_running = 1;
int total_vehicles = 15;

/* Shared memory — visible to both parent vehicle threads AND child controllers
 */
SharedState *g_shared = NULL;

static pthread_t light_thread_f10;
static pthread_t light_thread_f11;
static pthread_t watchdog_thread;
static pthread_t dashboard_thread;
static pid_t pid_f10 = -1;
static pid_t pid_f11 = -1;
static SDL_Window *g_window = NULL;

/* ──────────────────────────────────────────────────────────────────────────
 * Signal handler
 * ────────────────────────────────────────────────────────────────────────── */
typedef struct {
    LightState l0_ns, l0_ew, l1_ns, l1_ew;
    int p0_t, p0_q, p1_t, p1_q;
    int wait, cross, park, done;
    int log_count;
    int emergency;
} DashboardState;

void sigint_handler(int sig) {
  (void)sig;
  simulation_running = 0;
}

/* ──────────────────────────────────────────────────────────────────────────
 * Deadlock watchdog thread (FIX 9)
 *
 * Every 2 seconds: scan all vehicles. If any vehicle has been in
 * STATE_WAITING for > DEADLOCK_TIMEOUT_S seconds, broadcast on that
 * intersection's condition variable so the vehicle thread can detect
 * the timeout itself and take action.
 * ────────────────────────────────────────────────────────────────────────── */
static void *terminal_dashboard_thread(void *arg) {
    (void)arg;
    DashboardState last = {0};
    int first_run = 1;

    while (simulation_running) {
        DashboardState current = {0};
        
        /* 1. Collect Intersection States */
        current.l0_ns = intersections[0].ns_light;
        current.l0_ew = intersections[0].ew_light;
        current.l1_ns = intersections[1].ns_light;
        current.l1_ew = intersections[1].ew_light;
        current.emergency = (intersections[0].emergency_active || intersections[1].emergency_active);

        /* 2. Collect Parking States */
        current.p0_t = parking_lots[0].spots_taken;
        current.p0_q = parking_lots[0].queue_length;
        current.p1_t = parking_lots[1].spots_taken;
        current.p1_q = parking_lots[1].queue_length;

        /* 3. Collect Vehicle States */
        pthread_mutex_lock(&vehicles_mutex);
        for (int i = 0; i < total_vehicles; i++) {
            switch (vehicles[i].state) {
                case STATE_WAITING:  current.wait++;  break;
                case STATE_CROSSING: current.cross++; break;
                case STATE_PARKING:
                case STATE_PARKED:   current.park++;  break;
                case STATE_DONE:     current.done++;  break;
            }
        }
        pthread_mutex_unlock(&vehicles_mutex);

        /* 4. Collect Log Count */
        char entries[EVENT_LOG_SIZE][256];
        int count = 0;
        get_log_entries(entries, &count);
        current.log_count = count;

        /* 5. Compare and Print only if changed */
        if (first_run || memcmp(&current, &last, sizeof(DashboardState)) != 0) {
            printf("\n\n\033[1;36m═══════════════════════════════════════════════════════════════════════\033[0m\n");
            printf("              🚦 \033[1;37mF10/F11 TRAFFIC SIMULATION DASHBOARD\033[0m                \n");
            printf("\033[1;36m═══════════════════════════════════════════════════════════════════════\033[0m\n");

            printf("  \033[1;34m[ INTERSECTIONS ]\033[0m\n");
            printf("  📍 F10:  NS: %-10s EW: %-10s\n", light_label(current.l0_ns), light_label(current.l0_ew));
            printf("  📍 F11:  NS: %-10s EW: %-10s\n", light_label(current.l1_ns), light_label(current.l1_ew));
            printf("  🚨 Emergency System: %s\n\n",
                   current.emergency ? "\033[1;31mACTIVE\033[0m" : "\033[0;32mSTANDBY\033[0m");

            printf("  \033[1;34m[ PARKING LOTS ]\033[0m\n");
            printf("  🅿️  F10 Lot: Spots: [\033[1;33m%2d\033[0m/%d]  Queue: \033[1;33m%d\033[0m\n", current.p0_t, PARKING_SPOTS, current.p0_q);
            printf("  🅿️  F11 Lot: Spots: [\033[1;33m%2d\033[0m/%d]  Queue: \033[1;33m%d\033[0m\n\n", current.p1_t, PARKING_SPOTS, current.p1_q);

            printf("  \033[1;34m[ VEHICLE STATUS ]\033[0m\n");
            printf("  Total: \033[1;37m%d\033[0m | ⏸️  Wait: \033[1;31m%d\033[0m | 🚥 Cross: \033[1;32m%d\033[0m | 🅿️  Parked: \033[1;33m%d\033[0m | ✅ Done: \033[1;36m%d\033[0m\n\n",
                   total_vehicles, current.wait, current.cross, current.park, current.done);

            printf("  \033[1;34m[ RECENT EVENTS ]\033[0m\n");
            int show = count < 8 ? count : 8;
            for (int i = 0; i < show; i++) {
                printf("  \033[0;90m»\033[0m %s\n", entries[count - show + i]);
            }
            
            printf("\n\033[1;36m───────────────────────────────────────────────────────────────────────\033[0m\n");
            fflush(stdout);

            last = current;
            first_run = 0;
        }

        usleep(100000); /* Check for changes 10 times per second */
    }
    return NULL;
}

/* ──────────────────────────────────────────────────────────────────────────
 * Deadlock Watchdog Thread
 *
 * Monitors all active vehicles. If a vehicle remains in STATE_WAITING for
 * longer than DEADLOCK_TIMEOUT_S, it triggers a broadcast to wake up
 * waiting threads and resolve the potential gridlock.
 * ────────────────────────────────────────────────────────────────────────── */
static void *watchdog_fn(void *arg) {
    (void)arg;
    while (simulation_running) {
        usleep(2000000); /* Periodic check every 2 seconds */
        time_t now = time(NULL);
        
        for (int i = 0; i < total_vehicles; i++) {
            Vehicle *v = &vehicles[i];
            if (v->state == STATE_WAITING && v->wait_start > 0) {
                double waited = difftime(now, v->wait_start);
                if (waited > (double)DEADLOCK_TIMEOUT_S) {
                    /* Gridlock detected: Wake all waiters to re-evaluate state */
                    for (int j = 0; j < 2; j++) {
                        pthread_mutex_lock(&intersections[j].mutex);
                        pthread_cond_broadcast(&intersections[j].light_changed);
                        pthread_mutex_unlock(&intersections[j].mutex);
                    }
                }
            }
        }
    }
    return NULL;
}

/* ──────────────────────────────────────────────────────────────────────────
 * Vehicle initialisation
 * ────────────────────────────────────────────────────────────────────────── */
/* ──────────────────────────────────────────────────────────────────────────
 * Vehicle Initialization
 *
 * Sets up the initial properties for a vehicle, including its type,
 * priority, and starting route geometry.
 * ────────────────────────────────────────────────────────────────────────── */
static void init_vehicle(int idx) {
    Vehicle *v = &vehicles[idx];
    v->id = idx + 1;
    v->state = STATE_WAITING;
    v->wants_to_park = 0;
    v->color_index = idx % 5;
    v->rotation_deg = 0.0f;
    v->speed = 2.0f;
    v->wait_start = 0;
    v->history_len = 0;
    memset(v->history, 0, sizeof(v->history));

    /* Generate a unique per-thread seed for randomness */
    v->seed = (unsigned int)((time(NULL) ^ (unsigned long)(v->id * 2654435761UL)) & 0xFFFFFFFFu);

    /* Distribute vehicle types and priorities */
    int r = idx % 6;
    switch (r) {
        case 0: v->type = VEHICLE_AMBULANCE; v->priority = PRIORITY_EMERGENCY; break;
        case 1: v->type = VEHICLE_FIRETRUCK; v->priority = PRIORITY_EMERGENCY; break;
        case 2: v->type = VEHICLE_BUS;       v->priority = PRIORITY_BUS;       break;
        case 3: v->type = VEHICLE_CAR;       v->priority = PRIORITY_NORMAL;    break;
        case 4: v->type = VEHICLE_BIKE;      v->priority = PRIORITY_NORMAL;    break;
        case 5: v->type = VEHICLE_TRACTOR;   v->priority = PRIORITY_NORMAL;    break;
        default: v->type = VEHICLE_CAR;      v->priority = PRIORITY_NORMAL;    break;
    }

    /* Assign origin intersection and travel axis */
    v->origin_intersection = (idx % 2 == 0) ? INTER_F10 : INTER_F11;
    v->axis = idx % 3 == 2 ? 1 : 0;        /* Spread: 2 EW, 1 NS per triplet */
    v->entry_side = rand_r(&v->seed) % 2;  /* 0=Standard, 1=Reverse */
    v->destination = rand_r(&v->seed) % 3; /* STRAIGHT / LEFT / RIGHT */

    /* Off-screen initial coordinates */
    v->x = -200.0f;
    v->y = -200.0f;
    v->target_x = v->x;
    v->target_y = v->y;
}

/* ──────────────────────────────────────────────────────────────────────────
 * Graceful shutdown
 * ────────────────────────────────────────────────────────────────────────── */
/* ──────────────────────────────────────────────────────────────────────────
 * Graceful Shutdown
 *
 * Ensures all threads and child processes are terminated cleanly and
 * system resources (shared memory, semaphores, pipes) are released.
 * ────────────────────────────────────────────────────────────────────────── */
/* ──────────────────────────────────────────────────────────────────────────
 * Final Simulation Report
 *
 * Prints a comprehensive summary of all vehicle activities and their
 * final states in a formatted table.
 * ────────────────────────────────────────────────────────────────────────── */
static void print_final_report(void) {
    /* 
     * Table Width Calculation:
     * ID (6) + Type (18) + Origin (10) + Priority (13) + Status (12) + Journey (77) + separators (7) = 143 chars
     */
    /* Header Line */
    printf("\n\n\033[1;36m╔══════╤══════════════════╤══════════╤═════════════╤════════════╤═════════════════════════════════════════════════════════════════════════════╗\033[0m\n");
    /* Column Headers */
    printf("\033[1;36m║\033[0m  \033[1;37mID\033[0m  \033[1;36m│\033[0m  \033[1;37mVEHICLE TYPE\033[0m    \033[1;36m│\033[0m  \033[1;37mORIGIN\033[0m  \033[1;36m│\033[0m  \033[1;37mPRIORITY\033[0m   \033[1;36m│\033[0m  \033[1;37mSTATUS\033[0m    \033[1;36m│\033[0m  \033[1;37m%-73s\033[0m  \033[1;36m║\033[0m\n", "JOURNEY TIMELINE / ACTIVITY SUMMARY");
    /* Separator Line */
    printf("\033[1;36m╟──────┼──────────────────┼──────────┼─────────────┼────────────┼─────────────────────────────────────────────────────────────────────────────╢\033[0m\n");

    pthread_mutex_lock(&vehicles_mutex);
    for (int i = 0; i < total_vehicles; i++) {
        Vehicle *v = &vehicles[i];
        const char *origin = (v->origin_intersection == INTER_F10) ? "F10" : "F11";
        const char *pri = (v->priority == PRIORITY_EMERGENCY) ? "HIGH" : (v->priority == PRIORITY_BUS ? "MED" : "LOW");
        
        const char *st_text;
        const char *st_color;
        if (v->state == STATE_DONE) {
            st_text = "FINISHED"; st_color = "\033[1;32m";
        } else if (v->state == STATE_PARKED || v->state == STATE_PARKING) {
            st_text = "PARKED";   st_color = "\033[1;34m";
        } else {
            st_text = "STALLED";  st_color = "\033[1;33m";
        }

        /* 
         * Row widths (must total 143 chars including borders):
         * ID: 2+2+2=6 | Type: 2+14+2=18 | Origin: 2+6+2=10 | Priority: 2+9+2=13 | Status: 2+8+2=12 | Journey: 2+73+2=77
         */
        printf("\033[1;36m║\033[0m  %-2d  \033[1;36m│\033[0m  %-14s  \033[1;36m│\033[0m  %-6s  \033[1;36m│\033[0m  %-9s  \033[1;36m│\033[0m  %s%-8s\033[0m  \033[1;36m│\033[0m  %-73.73s  \033[1;36m║\033[0m\n",
               v->id, type_name(v->type), origin, pri, st_color, st_text, v->history);
    }
    pthread_mutex_unlock(&vehicles_mutex);

    printf("\033[1;36m╚══════╧══════════════════╧══════════╧═════════════╧════════════╧═════════════════════════════════════════════════════════════════════════════╝\033[0m\n\n");
}

static void shutdown_simulation(void) {
    simulation_running = 0;

    /* Wake all threads waiting on conditions */
    for (int i = 0; i < 2; i++) {
        pthread_mutex_lock(&intersections[i].mutex);
        pthread_cond_broadcast(&intersections[i].light_changed);
        pthread_mutex_unlock(&intersections[i].mutex);
    }
    for (int k = 0; k < PARKING_SPOTS; k++) {
        sem_post(&parking_lots[0].spots_sem);
        sem_post(&parking_lots[1].spots_sem);
    }

    /* 1. Join vehicle threads */
    for (int i = 0; i < total_vehicles; i++) {
        pthread_join(vehicles[i].thread, NULL);
    }
    printf("  \033[0;32m✓\033[0m Vehicle threads joined.\n");

    /* 2. Join light + watchdog + dashboard threads */
    pthread_join(light_thread_f10, NULL);
    pthread_join(light_thread_f11, NULL);
    pthread_join(watchdog_thread, NULL);
    pthread_join(dashboard_thread, NULL);

    /* 3. Signal child controllers to shutdown */
    PipeMessage smsg;
    memset(&smsg, 0, sizeof(smsg));
    smsg.msg_type = MSG_SHUTDOWN;
    write(pipe_f10_to_f11[1], &smsg, sizeof(PipeMessage));
    write(pipe_f11_to_f10[1], &smsg, sizeof(PipeMessage));

    /* 4. Wait for controller processes */
    if (pid_f10 > 0) waitpid(pid_f10, NULL, 0);
    if (pid_f11 > 0) waitpid(pid_f11, NULL, 0);
    printf("  \033[0;32m✓\033[0m Controller processes exited.\n");

    /* 5. Destroy synchronization primitives */
    sem_destroy(&parking_lots[0].spots_sem);
    sem_destroy(&parking_lots[0].queue_sem);
    sem_destroy(&parking_lots[1].spots_sem);
    sem_destroy(&parking_lots[1].queue_sem);

    for (int i = 0; i < 2; i++) {
        pthread_mutex_destroy(&intersections[i].mutex);
        pthread_cond_destroy(&intersections[i].light_changed);
        pthread_mutex_destroy(&parking_lots[i].display_mutex);
    }
    pthread_mutex_destroy(&vehicles_mutex);

    /* 6. Close pipes and unmap shared memory */
    close(pipe_f10_to_f11[0]); close(pipe_f10_to_f11[1]);
    close(pipe_f11_to_f10[0]); close(pipe_f11_to_f10[1]);

    if (g_shared) {
        munmap(g_shared, sizeof(SharedState));
        g_shared = NULL;
    }

    /* 7. Final SDL cleanup */
    cleanup_renderer();
    TTF_Quit();
    IMG_Quit();
    if (g_window) SDL_DestroyWindow(g_window);
    SDL_Quit();

    printf("\033[1;32m[SHUTDOWN]\033[0m Simulation terminated successfully.\n");
    fflush(stdout);
}

/* ──────────────────────────────────────────────────────────────────────────
 * Entry point
 * ────────────────────────────────────────────────────────────────────────── */
int main(int argc, char *argv[]) {
  srand(time(0));
  setbuf(stdout, NULL);

  /* FIX 6: default to exactly MAX_VEHICLES (15); allow override from CLI */
  if (argc > 1) {
    int n = atoi(argv[1]);
    if (n > 0 && n <= MAX_VEHICLES)
      total_vehicles = n;
  }

  printf("[SIM] Simulation started. Vehicles: %d | Intersections: F10, F11\n",
         total_vehicles);

  /* FIX 1: Allocate shared memory BEFORE fork so both processes share it */
  g_shared = mmap(NULL, sizeof(SharedState), PROT_READ | PROT_WRITE,
                  MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  if (g_shared == MAP_FAILED) {
    perror("mmap");
    return 1;
  }
  g_shared->emergency_flag[0] = 0;
  g_shared->emergency_flag[1] = 0;
  g_shared->pending_ack[0]    = 0;
  g_shared->pending_ack[1]    = 0;

  /* Create pipes BEFORE fork */
  if (pipe(pipe_f10_to_f11) < 0 || pipe(pipe_f11_to_f10) < 0) {
    perror("pipe");
    return 1;
  }

  /* Fork F10 controller */
  pid_f10 = fork();
  if (pid_f10 < 0) {
    perror("fork F10");
    return 1;
  }
  if (pid_f10 == 0) {
    /* child F10: reads from f11→f10, writes to f10→f11 */
    close(pipe_f10_to_f11[0]);
    close(pipe_f11_to_f10[1]);
    run_controller(INTER_F10, pipe_f11_to_f10[0], pipe_f10_to_f11[1]);
    /* run_controller calls exit(0) */
  }

  /* Fork F11 controller */
  pid_f11 = fork();
  if (pid_f11 < 0) {
    perror("fork F11");
    return 1;
  }
  if (pid_f11 == 0) {
    /* child F11: reads from f10→f11, writes to f11→f10 */
    close(pipe_f11_to_f10[0]);
    close(pipe_f10_to_f11[1]);
    run_controller(INTER_F11, pipe_f10_to_f11[0], pipe_f11_to_f10[1]);
    /* run_controller calls exit(0) */
  }

  /* Parent: close child-side ends of pipes */
  close(pipe_f10_to_f11[0]);
  close(pipe_f11_to_f10[0]);

  printf("[SIM] Controller F10 spawned (PID: %d)\n", pid_f10);
  printf("[SIM] Controller F11 spawned (PID: %d)\n", pid_f11);

  signal(SIGINT, sigint_handler);

  /* Init subsystems */
  init_intersections();
  init_parking_lots();

  /* WSL2/WSLg SDL fixes */
  setenv("SDL_X11_NOSHM", "1", 1);
  /* setenv("SDL_RENDER_DRIVER", "software", 1); */
  if (getenv("WAYLAND_DISPLAY")) {
    setenv("SDL_VIDEODRIVER", "wayland", 1);
  }

  printf("[SIM] Attempting SDL_Init... (WAYLAND_DISPLAY=%s, DISPLAY=%s)\n",
         getenv("WAYLAND_DISPLAY") ? getenv("WAYLAND_DISPLAY") : "(null)",
         getenv("DISPLAY") ? getenv("DISPLAY") : "(null)");

  if (SDL_Init(SDL_INIT_VIDEO) < 0) {
    printf("[SIM] SDL_Init failed: %s, retrying without driver hint...\n",
           SDL_GetError());
    unsetenv("SDL_VIDEODRIVER");
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
      fprintf(stderr, "[SIM] SDL_Init FATAL: %s\n", SDL_GetError());
      return 1;
    }
  }
  printf("[SIM] SDL Initialized using driver: %s\n",
         SDL_GetCurrentVideoDriver());

  g_window = SDL_CreateWindow("F10/F11 Traffic Intersection Simulator",
                              SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                              WINDOW_WIDTH, WINDOW_HEIGHT, SDL_WINDOW_SHOWN);
  if (!g_window) {
    fprintf(stderr, "SDL_CreateWindow: %s\n", SDL_GetError());
    return 1;
  }

  if (init_renderer(g_window) < 0) {
    fprintf(stderr, "Renderer init failed.\n");
    return 1;
  }

  /* Spawn traffic light threads */
  pthread_create(&light_thread_f10, NULL, traffic_light_thread,
                 &intersections[0]);
  pthread_create(&light_thread_f11, NULL, traffic_light_thread,
                 &intersections[1]);

  /* FIX 9: Start deadlock watchdog + terminal dashboard */
  pthread_create(&watchdog_thread, NULL, watchdog_fn, NULL);
  pthread_create(&dashboard_thread, NULL, terminal_dashboard_thread, NULL);

  /* Init and spawn vehicle threads */
  for (int i = 0; i < total_vehicles; i++) {
    init_vehicle(i);
  }
  for (int i = 0; i < total_vehicles; i++) {
    if (pthread_create(&vehicles[i].thread, NULL, vehicle_thread,
                       &vehicles[i]) != 0) {
      perror("pthread_create vehicle");
    }
  }

  /* ── Main render loop (~60 FPS) ── */
  int all_done_frames = 0;
  Uint32 last_ticks = SDL_GetTicks();

  while (simulation_running) {
    Uint32 current_ticks = SDL_GetTicks();
    /* Global Delta Time (seconds since last frame) */
    float dt = (current_ticks - last_ticks) / 1000.0f;
    last_ticks = current_ticks;
    (void)dt; /* Suppress unused warning while maintaining high-precision timing logic */

    SDL_Event e;
    while (SDL_PollEvent(&e)) {
      if (e.type == SDL_QUIT)
        simulation_running = 0;
      if (e.type == SDL_KEYDOWN && e.key.keysym.sym == SDLK_ESCAPE)
        simulation_running = 0;
    }

    /* Clear to magenta first (helps debug map draw failures) */
    SDL_SetRenderDrawColor(g_renderer, 255, 0, 255, 255);
    SDL_RenderClear(g_renderer);

    render_tilemap();
    render_traffic_light(0, 387, 210);
    render_traffic_light(1, 1476, 210);

    pthread_mutex_lock(&vehicles_mutex);
    for (int i = 0; i < total_vehicles; i++) {
      if (vehicles[i].state != STATE_DONE) {
        render_vehicle_at(i);
      }
    }
    pthread_mutex_unlock(&vehicles_mutex);

    render_hud();
    SDL_RenderPresent(g_renderer);
    /* SDL_Delay(16) removed to allow VSync-driven 60 FPS without jitter */

    /* FIX 6: auto-shutdown when all vehicles complete */
    int done_count = 0;
    for (int i = 0; i < total_vehicles; i++) {
      if (vehicles[i].state == STATE_DONE)
        done_count++;
    }
    if (done_count == total_vehicles) {
      all_done_frames++;
      if (all_done_frames == 1) {
        printf("[SIM] All %d vehicles processed.\n", total_vehicles);
        fflush(stdout);
      }
      /* Give 1 second of idle display then auto-close */
      if (all_done_frames > 60) {
        simulation_running = 0;
      }
    } else {
      all_done_frames = 0;
    }
  }

  print_final_report();
  shutdown_simulation();
  exit(0);
  return 0;
}
