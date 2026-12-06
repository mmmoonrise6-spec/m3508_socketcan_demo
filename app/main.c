#include "motor_task.h"

#include <signal.h>
#include <stdlib.h>

static volatile sig_atomic_t keep_running = 1;

static void handle_exit_signal(int sig)
{
    (void)sig;
    keep_running = 0;
}

int main(int argc, char *argv[])
{
    const char *ifname = (argc > 1) ? argv[1] : "vcan0";
    const float target_rpm = (argc > 2) ? strtof(argv[2], NULL) : 300.0f;

    signal(SIGINT, handle_exit_signal);
    signal(SIGTERM, handle_exit_signal);

    motor_task_run(ifname, target_rpm, &keep_running);
    return 0;
}
