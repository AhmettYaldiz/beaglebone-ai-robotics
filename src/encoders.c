#include "internal.h"
#include <errno.h>
#include <limits.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

static int encoder_gpios[2] = {-1, -1};

int encoders_ready(void)
{
    return encoder_gpios[0] >= 0;
}

int encoders_init(const struct gpio_map *gpios)
{
    const int numbers[2] = {gpios->numbers[GPIO_ENC_RIGHT], gpios->numbers[GPIO_ENC_LEFT]};
    for (size_t i = 0; i < 2; ++i) {
        int gpio = numbers[i];
        if (hw_gpio_export(gpio) < 0 || hw_gpio_set_direction(gpio, "in") < 0) return -1;
        char path[128];
        if (hw_gpio_path(gpio, "edge", path, sizeof path) < 0 || hw_write(path, "both") < 0) {
            fprintf(stderr, "GPIO%d does not support sysfs edge interrupts.\n", gpio);
            return -1;
        }
    }
    encoder_gpios[0] = numbers[0];
    encoder_gpios[1] = numbers[1];
    return 0;
}

int robot_init_encoders(void)
{
    if (encoders_ready()) return 0;
    struct gpio_map gpios;
    if (hw_gpio_resolve(GPIO_GROUP_ENCODERS, &gpios) < 0) return -1;
    return encoders_init(&gpios);
}

void encoders_reset(void)
{
    encoder_gpios[0] = -1;
    encoder_gpios[1] = -1;
}

struct robot_encoder_counter {
    struct pollfd inputs[2];
    uint64_t totals[2];
};

static void close_encoder_inputs(robot_encoder_counter_t *counter)
{
    for (size_t i = 0; i < 2; ++i) {
        if (counter->inputs[i].fd >= 0) close(counter->inputs[i].fd);
    }
}

static int open_encoder_inputs(robot_encoder_counter_t *counter)
{
    *counter = (robot_encoder_counter_t){
        .inputs = {{.fd = -1, .events = POLLPRI | POLLERR},
                   {.fd = -1, .events = POLLPRI | POLLERR}}
    };
    if (robot_init_encoders() < 0) return -1;

    int error;
    for (size_t i = 0; i < 2; ++i) {
        counter->inputs[i].fd = hw_gpio_open(encoder_gpios[i]);
        if (counter->inputs[i].fd < 0) {
            error = errno;
            perror("encoder open");
            goto fail;
        }
        /* Read once to acknowledge any notification that predates this count. */
        int level;
        if (hw_gpio_read_fd(counter->inputs[i].fd, &level) < 0) {
            error = errno;
            goto fail;
        }
    }
    return 0;

fail:
    close_encoder_inputs(counter);
    errno = error;
    return -1;
}

static int poll_encoder_inputs(robot_encoder_counter_t *counter, int timeout_ms)
{
    int ready = poll(counter->inputs, 2, timeout_ms);
    if (ready <= 0) {
        if (ready < 0 && errno != EINTR) perror("poll encoders");
        return ready;
    }
    for (size_t i = 0; i < 2; ++i) {
        short events = counter->inputs[i].revents;
        if (events & (POLLNVAL | POLLHUP)) {
            fprintf(stderr, "Invalid encoder file descriptor.\n");
            errno = EIO;
            return -1;
        }
        if (events & (POLLPRI | POLLERR)) {
            int level;
            if (hw_gpio_read_fd(counter->inputs[i].fd, &level) < 0) return -1;
            ++counter->totals[i];
        }
    }
    return ready;
}

int robot_encoders_open(robot_encoder_counter_t **counter)
{
    if (!counter) {
        errno = EINVAL;
        return -1;
    }
    *counter = NULL;
    robot_encoder_counter_t *session = malloc(sizeof *session);
    if (!session) return -1;
    if (open_encoder_inputs(session) < 0) {
        int error = errno;
        free(session);
        errno = error;
        return -1;
    }
    *counter = session;
    return 0;
}

int robot_encoders_update(robot_encoder_counter_t *counter,
                          unsigned timeout_ms,
                          uint64_t *right_total,
                          uint64_t *left_total)
{
    if (!counter || !right_total || !left_total || timeout_ms > INT_MAX) {
        errno = EINVAL;
        return -1;
    }
    if (poll_encoder_inputs(counter, (int)timeout_ms) < 0) return -1;
    *right_total = counter->totals[0];
    *left_total = counter->totals[1];
    return 0;
}

void robot_encoders_close(robot_encoder_counter_t *counter)
{
    if (!counter) return;
    close_encoder_inputs(counter);
    free(counter);
}

static int monotonic_ms(uint64_t *milliseconds)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) < 0) return -1;
    *milliseconds = (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
    return 0;
}

int robot_count_encoder_transitions(unsigned duration_ms,
                                    unsigned *right_transitions,
                                    unsigned *left_transitions)
{
    if (!right_transitions || !left_transitions || duration_ms < 1 || duration_ms > 60000) {
        errno = EINVAL;
        return -1;
    }
    robot_encoder_counter_t counter;
    if (open_encoder_inputs(&counter) < 0) return -1;
    int result = -1;
    uint64_t start;
    if (monotonic_ms(&start) < 0) goto cleanup;
    while (1) {
        uint64_t current;
        if (monotonic_ms(&current) < 0) goto cleanup;
        uint64_t elapsed_ms = current - start;
        if (elapsed_ms >= duration_ms) break;
        int ready = poll_encoder_inputs(&counter, (int)(duration_ms - elapsed_ms));
        if (ready < 0) goto cleanup;
        if (ready == 0) break;
    }
    *right_transitions = (unsigned)counter.totals[0];
    *left_transitions = (unsigned)counter.totals[1];
    result = 0;

cleanup:
    close_encoder_inputs(&counter);
    return result;
}
