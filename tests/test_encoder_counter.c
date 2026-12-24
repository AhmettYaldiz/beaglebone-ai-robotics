#include "internal.h"
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

enum { RIGHT_GPIO = 177, LEFT_GPIO = 208, RIGHT_FD = 11, LEFT_FD = 12 };

static unsigned opens[2], closes[2], reads[2];
static int fail_open_gpio = -1;
static int fail_read_fd = -1;
static int poll_error, last_timeout_ms;
static short ready_events[2];

int hw_gpio_resolve(unsigned groups, struct gpio_map *map)
{
    assert(groups == GPIO_GROUP_ENCODERS);
    map->numbers[GPIO_ENC_RIGHT] = RIGHT_GPIO;
    map->numbers[GPIO_ENC_LEFT] = LEFT_GPIO;
    return 0;
}

int hw_gpio_export(int number)
{
    assert(number == RIGHT_GPIO || number == LEFT_GPIO);
    return 0;
}

int hw_gpio_set_direction(int number, const char *direction)
{
    assert(strcmp(direction, "in") == 0);
    return hw_gpio_export(number);
}

int hw_gpio_path(int number, const char *attribute, char *dest, size_t size)
{
    assert(strcmp(attribute, "edge") == 0);
    return snprintf(dest, size, "gpio%d/edge", number) >= (int)size ? -1 : 0;
}

int hw_write(const char *path, const char *value)
{
    assert(strcmp(value, "both") == 0);
    assert(strcmp(path, "gpio177/edge") == 0 || strcmp(path, "gpio208/edge") == 0);
    return 0;
}

int hw_gpio_open(int number)
{
    assert(number == RIGHT_GPIO || number == LEFT_GPIO);
    if (number == fail_open_gpio) {
        errno = EACCES;
        return -1;
    }
    ++opens[number == LEFT_GPIO];
    return number == LEFT_GPIO ? LEFT_FD : RIGHT_FD;
}

int hw_gpio_read_fd(int fd, int *value)
{
    assert(fd == RIGHT_FD || fd == LEFT_FD);
    ++reads[fd == LEFT_FD];
    if (fd == fail_read_fd) {
        errno = EIO;
        return -1;
    }
    *value = 0;
    return 0;
}

int encoder_test_close(int fd)
{
    assert(fd == RIGHT_FD || fd == LEFT_FD);
    ++closes[fd == LEFT_FD];
    return 0;
}

int encoder_test_poll(struct pollfd *inputs, nfds_t count, int timeout_ms)
{
    assert(count == 2);
    assert(inputs[0].fd == RIGHT_FD && inputs[1].fd == LEFT_FD);
    assert(inputs[0].events == (POLLPRI | POLLERR));
    assert(inputs[1].events == (POLLPRI | POLLERR));
    last_timeout_ms = timeout_ms;
    if (poll_error) {
        errno = poll_error;
        return -1;
    }

    int ready = 0;
    for (size_t i = 0; i < 2; ++i) {
        inputs[i].revents = ready_events[i];
        if (ready_events[i]) ++ready;
        ready_events[i] = 0;
    }
    return ready;
}

int main(void)
{
    robot_encoder_counter_t *counter;
    uint64_t right, left;

    assert(robot_encoders_open(&counter) == 0);
    assert(reads[0] == 1 && reads[1] == 1);
    assert(robot_encoders_update(counter, 0, &right, &left) == 0);
    assert(last_timeout_ms == 0 && right == 0 && left == 0);

    ready_events[0] = POLLPRI;
    ready_events[1] = POLLPRI | POLLERR;
    assert(robot_encoders_update(counter, 25, &right, &left) == 0);
    assert(last_timeout_ms == 25 && right == 1 && left == 1);
    ready_events[1] = POLLPRI;
    assert(robot_encoders_update(counter, 25, &right, &left) == 0);
    assert(right == 1 && left == 2);
    assert(robot_encoders_update(counter, 25, &right, &left) == 0);
    assert(right == 1 && left == 2 && opens[0] == 1 && opens[1] == 1);
    assert(closes[0] == 0 && closes[1] == 0);

    assert(robot_encoders_update(counter, (unsigned)INT_MAX + 1, &right, &left) < 0);
    assert(errno == EINVAL && last_timeout_ms == 25);
    poll_error = EINTR;
    assert(robot_encoders_update(counter, 25, &right, &left) < 0 && errno == EINTR);
    assert(right == 1 && left == 2);
    poll_error = 0;

    ready_events[0] = POLLPRI;
    ready_events[1] = POLLPRI;
    fail_read_fd = LEFT_FD;
    assert(robot_encoders_update(counter, 25, &right, &left) < 0);
    assert(right == 1 && left == 2);
    fail_read_fd = -1;
    assert(robot_encoders_update(counter, 25, &right, &left) == 0);
    assert(right == 2 && left == 2); /* The acknowledged right event is kept. */
    robot_encoders_close(counter);
    assert(closes[0] == 1 && closes[1] == 1);

    fail_open_gpio = LEFT_GPIO;
    assert(robot_encoders_open(&counter) < 0);
    assert(counter == NULL && errno == EACCES && closes[0] == 2 && closes[1] == 1);
    fail_open_gpio = -1;
    assert(robot_encoders_open(&counter) == 0);
    assert(robot_encoders_update(counter, 0, &right, &left) == 0 && right == 0 && left == 0);
    robot_encoders_close(counter);

    unsigned window_right, window_left;
    ready_events[0] = POLLPRI;
    assert(robot_count_encoder_transitions(60000, &window_right, &window_left) == 0);
    assert(window_right == 1 && window_left == 0);
    assert(opens[0] == closes[0] && opens[1] == closes[1]);
    puts("OK: continuous encoder updates, timeout, recovery and fixed-window counting");
}
