#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "main.h"

typedef struct {
    int msg_type;
    int vehicle_id;
    int vehicle_type;
    int from_inter;
    int to_inter;
    int direction;
} PipeMessage;

extern int pipe_f10_to_f11[2];
extern int pipe_f11_to_f10[2];

void run_controller(int my_id, int read_fd, int write_fd);

#endif
