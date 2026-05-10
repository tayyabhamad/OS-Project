#ifndef UTILS_H
#define UTILS_H

#define EVENT_LOG_SIZE 8

void log_event(const char* fmt, ...);
void get_log_entries(char out[][256], int* count);

#endif
