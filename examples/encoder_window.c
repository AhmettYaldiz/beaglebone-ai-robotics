#include <stdio.h>
#include "robot.h"

int main(void)
{
    if (robot_init_encoders() < 0)
        return 1;

    puts("Turn the wheels by hand for two seconds.");
    fflush(stdout);

    unsigned right, left;
    int rc = robot_count_encoder_transitions(2000, &right, &left);
    if (rc == 0)
        printf("Right: %u  Left: %u transitions\n", right, left);
    else
        fputs("Could not count encoder transitions.\n", stderr);

    robot_close();
    return rc == 0 ? 0 : 1;
}
