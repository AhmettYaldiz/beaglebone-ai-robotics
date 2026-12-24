#include <stdio.h>
#include "robot.h"

int main(void)
{
    if (robot_init_sonar() < 0)
        return 1;

    double distance;
    int rc = robot_read_distance_cm(&distance);
    if (rc == 0) {
        printf("Distance: %.1f cm\n", distance);
        puts(distance < 25.0 ? "Obstacle nearby" : "Path clear");
    } else {
        puts("No valid distance reading");
    }

    robot_close();
    return rc == 0 ? 0 : 1;
}
