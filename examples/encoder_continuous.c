#include <inttypes.h>
#include <stdio.h>
#include "robot.h"

int main(void)
{
    robot_encoder_counter_t *counter;
    if (robot_encoders_open(&counter) < 0)
        return 1;

    int rc = 0;
    for (unsigned i = 0; i < 20; ++i) {
        uint64_t right, left;
        if (robot_encoders_update(counter, 100, &right, &left) < 0) {
            rc = 1;
            break;
        }
        printf("Right: %" PRIu64 "  Left: %" PRIu64 "\n", right, left);
    }

    robot_encoders_close(counter);
    robot_close();
    return rc;
}
