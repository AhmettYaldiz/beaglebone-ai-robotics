#define _POSIX_C_SOURCE 200809L
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "robot.h"

static volatile sig_atomic_t interrupted;

static void handle_signal(int signal_number)
{
    (void)signal_number;
    interrupted = 1;
}

int main(void)
{
    if (!isatty(STDIN_FILENO)) {
        fputs("Run this example in an interactive terminal.\n", stderr);
        return 1;
    }

    struct sigaction action = {.sa_handler = handle_signal};
    if (sigemptyset(&action.sa_mask) < 0 ||
        sigaction(SIGINT, &action, NULL) < 0 ||
        sigaction(SIGTERM, &action, NULL) < 0) {
        perror("Could not install signal handlers");
        return 1;
    }

    if (robot_init_motors() < 0)
        return 1;

    printf("With the robot secured and its wheels raised, connect motor power.\n"
           "Type YES to run the right motor or press Ctrl+C to cancel: ");
    fflush(stdout);

    int rc = 1;
    char answer[8];
    if (!interrupted && fgets(answer, sizeof answer, stdin) &&
        strcmp(answer, "YES\n") == 0 && !interrupted &&
        robot_set_motor(MOTOR_RIGHT, MOTOR_FORWARD, 40) == 0) {
        const struct timespec pulse = {.tv_nsec = 700000000L};
        if (!interrupted && nanosleep(&pulse, NULL) == 0)
            rc = 0;
    }

    if (robot_stop() < 0)
        rc = 1;
    robot_close();
    return interrupted ? 1 : rc;
}
