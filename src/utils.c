/* ──────────────────────────────────────────────────────────────────────────
 *  Utility Functions
 * ──────────────────────────────────────────────────────────────────────────
 *  Provides event logging, thread-safe message buffering, and other
 *  shared helper routines.
 * ────────────────────────────────────────────────────────────────────────── */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include "utils.h"

static char       event_log[EVENT_LOG_SIZE][256];
static int        log_head = 0;
static int        log_count = 0;
static pthread_mutex_t log_mutex = PTHREAD_MUTEX_INITIALIZER;

void log_event(const char* fmt, ...) {
    time_t now = time(NULL);
    struct tm* t = localtime(&now);

    char msg[240];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    char line[256];
    snprintf(line, sizeof(line), "[%02d:%02d] %s", t->tm_min, t->tm_sec, msg);


    pthread_mutex_lock(&log_mutex);
    strncpy(event_log[log_head % EVENT_LOG_SIZE], line, 255);
    event_log[log_head % EVENT_LOG_SIZE][255] = '\0';
    log_head++;
    if (log_count < EVENT_LOG_SIZE) log_count++;
    pthread_mutex_unlock(&log_mutex);
}

void get_log_entries(char out[][256], int* count) {
    pthread_mutex_lock(&log_mutex);
    *count = log_count;
    int n = log_count < EVENT_LOG_SIZE ? log_count : EVENT_LOG_SIZE;
    for (int i = 0; i < n; i++) {
        int idx = (log_head - n + i + EVENT_LOG_SIZE * 100) % EVENT_LOG_SIZE;
        strncpy(out[i], event_log[idx], 255);
        out[i][255] = '\0';
    }
    pthread_mutex_unlock(&log_mutex);
}
