#include "internal.h"
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

static int trig_fd = -1;
static int echo_fd = -1;

static uint64_t monotonic_ns(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t) < 0) return 0;
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

static int write_trigger(int value)
{
    if (trig_fd < 0) return -1;
    if (lseek(trig_fd, 0, SEEK_SET) < 0) return -1;
    char c = value ? '1' : '0';
    return write(trig_fd, &c, 1) == 1 ? 0 : -1;
}

int sonar_init(const struct gpio_map *gpios)
{
    int trig = gpios->numbers[GPIO_TRIG];
    int echo = gpios->numbers[GPIO_ECHO];
    if (hw_gpio_export(trig) < 0 ||
        hw_gpio_export(echo) < 0 ||
        hw_gpio_set_direction(trig, "low") < 0 ||
        hw_gpio_set_direction(echo, "in") < 0) return -1;
    char path[128];
    if (hw_gpio_path(trig, "value", path, sizeof path) < 0) return -1;
    trig_fd = open(path, O_WRONLY | O_CLOEXEC);
    if (trig_fd < 0) {
        perror("Could not open sonar TRIG");
        return -1;
    }
    echo_fd = hw_gpio_open(echo);
    if (echo_fd >= 0 && write_trigger(0) == 0) return 0;

    int error = errno;
    perror(echo_fd < 0 ? "Could not open sonar ECHO" : "Could not set sonar TRIG low");
    sonar_close();
    errno = error;
    return -1;
}

void sonar_close(void)
{
    if (trig_fd >= 0) {
        write_trigger(0);
        close(trig_fd);
        trig_fd = -1;
    }
    if (echo_fd >= 0) { close(echo_fd); echo_fd = -1; }
}

/* Waits for a logic level with a CLOCK_MONOTONIC timeout.
 * Sysfs timing is approximate and has no real-time guarantee.
 */
static int wait_for_echo(int level, unsigned timeout_us, uint64_t *timestamp)
{
    uint64_t start = monotonic_ns();
    if (start == 0) return -1;
    for (;;) {
        int sampled_level;
        if (hw_gpio_read_fd(echo_fd, &sampled_level) < 0) return -1;
        if (sampled_level == level) {
            if (timestamp) *timestamp = monotonic_ns();
            return 0;
        }
        uint64_t current = monotonic_ns();
        if (current == 0) return -1;
        if ((current - start) / 1000ULL >= timeout_us) {
            errno = ETIMEDOUT;
            return -1;
        }
    }
}

int robot_read_distance_cm(double *cm)
{
    if (!cm || trig_fd < 0 || echo_fd < 0) {
        errno = EINVAL;
        return -1;
    }
    /* Wait for ECHO to go low before starting a measurement. */
    if (wait_for_echo(0, 50000, NULL) < 0) {
        fprintf(stderr, "Sonar: ECHO did not go low.\n");
        return -1;
    }
    if (write_trigger(0) < 0) return -1;
    usleep(4);
    if (write_trigger(1) < 0) return -1;
    uint64_t pulse_start = monotonic_ns();
    while (monotonic_ns() - pulse_start < 12000ULL) { /* Approximately 12 us pulse. */ }
    if (write_trigger(0) < 0) return -1;

    uint64_t rising_edge, falling_edge;
    if (wait_for_echo(1, 30000, &rising_edge) < 0) {
        fprintf(stderr, "Sonar: timed out waiting for the rising edge.\n");
        return -1;
    }
    if (wait_for_echo(0, 60000, &falling_edge) < 0) {
        fprintf(stderr, "Sonar: timed out waiting for the falling edge.\n");
        return -1;
    }
    if (falling_edge <= rising_edge) { errno = ERANGE; return -1; }
    double duration_us = (double)(falling_edge - rising_edge) / 1000.0;
    *cm = (duration_us * 0.0343) / 2.0;
    if (*cm < 2.0 || *cm > 400.0) { errno = ERANGE; return -1; }
    return 0;
}
