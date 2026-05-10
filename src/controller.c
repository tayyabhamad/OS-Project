/* ──────────────────────────────────────────────────────────────────────────
 *  Traffic Intersection Controller
 * ──────────────────────────────────────────────────────────────────────────
 *  Runs in child processes. Manages IPC between intersections via pipes
 *  to coordinate emergency vehicle passage.
 * ────────────────────────────────────────────────────────────────────────── */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/select.h>
#include <string.h>
#include "controller.h"
#include "main.h"

int pipe_f10_to_f11[2];
int pipe_f11_to_f10[2];

/* ──────────────────────────────────────────────────────────────────────────
 * Controller Process Main Loop
 *
 * my_id    : INTER_F10 or INTER_F11
 * read_fd  : Pipe end for incoming messages
 * write_fd : Pipe end for outgoing acknowledgements
 * ────────────────────────────────────────────────────────────────────────── */
void run_controller(int my_id, int read_fd, int write_fd) {
    setbuf(stdout, NULL);
    const char* myname = (my_id == INTER_F10) ? "F10" : "F11";
    /* Index into g_shared arrays: F10→0, F11→1 */
    int my_idx = (my_id == INTER_F10) ? 0 : 1;
    printf("[\033[1;36m%s\033[0m Controller PID:%d] Started. Listening for signals...\n", myname, getpid());

    PipeMessage msg;

    while (1) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(read_fd, &rfds);
        struct timeval tv = { 0, 100000 };  /* 100 ms timeout */

        int ret = select(read_fd + 1, &rfds, NULL, NULL, &tv);
        if (ret < 0) break;   /* interrupted / error */

        if (ret > 0) {
            ssize_t n = read(read_fd, &msg, sizeof(PipeMessage));
            if (n <= 0) break;  /* pipe closed (parent shut down) */

            if (msg.msg_type == MSG_EMERGENCY) {
                printf("[\033[1;31mPIPE %s\033[0m] Received EMERGENCY signal — clearing intersection\n", myname);
                fflush(stdout);
                printf("[\033[1;31m%s Controller\033[0m] 🚨 Emergency vehicle #%d (%s) incoming from F%d!\n",
                       myname, msg.vehicle_id,
                       (msg.vehicle_type == 0) ? "AMBULANCE" : "FIRETRUCK",
                       msg.from_inter);
                fflush(stdout);

                /* Bug 1/2 fix: set the shared-memory flag so the parent
                 * light thread activates emergency mode at this intersection */
                if (g_shared) {
                    g_shared->emergency_flag[my_idx] = 1;
                    /* Bug 3 fix: signal parent to send CLEAR:READY AFTER the
                     * emergency vehicle has actually finished crossing — do NOT
                     * write the ACK pipe message here.                        */
                    g_shared->pending_ack[my_idx] = 1;
                }

            } else if (msg.msg_type == MSG_CLEAR_ACK) {
                printf("[\033[1;32mPIPE %s\033[0m] \033[1;32mCLEAR:READY\033[0m\n", myname);
                fflush(stdout);
                printf("[\033[1;32m%s Controller\033[0m] ✅ Received CLEAR_ACK for vehicle #%d\n",
                       myname, msg.vehicle_id);
                fflush(stdout);

                /* Clear our own emergency flag — vehicles can now resume */
                if (g_shared) {
                    g_shared->emergency_flag[my_idx] = 0;
                }

            } else if (msg.msg_type == MSG_SHUTDOWN) {
                printf("[%s Controller] Shutdown signal received. Exiting.\n", myname);
                break;
            }
        }
    }

    close(read_fd);
    close(write_fd);
    printf("[%s Controller PID:%d] Exiting cleanly.\n", myname, getpid());
    exit(0);
}

