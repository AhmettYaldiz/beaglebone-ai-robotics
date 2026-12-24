#include "internal.h"
#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>

static int motors_ready;
static struct gpio_map motor_gpios;
static int motor_lock_fd = -1;
static int sonar_ready;
static int shutdown_registered;

int robot_motors_ready(void) { return motors_ready; }

int robot_motor_gpio(enum gpio_signal signal)
{
    return motor_gpios.numbers[signal];
}

static int check_sysfs_permissions(void)
{
    if (geteuid() != 0) {
        fprintf(stderr, "Run with sudo to access sysfs.\n");
        return -1;
    }
    return 0;
}

static int acquire_motor_lock(void)
{
    int fd = open("/run/lock/robot-base-motores.lock",
                  O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0) {
        perror("Could not open the motor lock file");
        return -1;
    }
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
        int error = errno;
        close(fd);
        errno = error;
        perror("Could not acquire the motor lock");
        return -1;
    }
    motor_lock_fd = fd;
    return 0;
}

static void release_motor_lock(void)
{
    if (motor_lock_fd >= 0) {
        close(motor_lock_fd);
        motor_lock_fd = -1;
    }
}

static int register_shutdown(void)
{
    if (shutdown_registered) return 0;
    if (atexit(robot_close) != 0) {
        fputs("Could not register the robot shutdown handler.\n", stderr);
        return -1;
    }
    shutdown_registered = 1;
    return 0;
}

static int prepare_subsystems(unsigned groups, struct gpio_map *gpios)
{
    if (check_sysfs_permissions() < 0 || hw_gpio_resolve(groups, gpios) < 0) return -1;
    return register_shutdown();
}

static int init_motors(const struct gpio_map *gpios)
{
    if (acquire_motor_lock() < 0) return -1;
    motor_gpios = *gpios;
    if (hw_pwm_init() == 0 && hw_gpio_init_motors(&motor_gpios) == 0) {
        motors_ready = 1;
        return 0;
    }

    fputs("Motor initialization failed. Keep motor power disconnected.\n", stderr);
    /* PWM initialization can fail with only one channel exported. */
    (void)hw_pwm_stop();
    for (size_t i = 0; i < MOTOR_DIRECTION_GPIO_COUNT; ++i) {
        int gpio = robot_motor_gpio(motor_direction_gpios[i]);
        char path[128];
        if (hw_gpio_path(gpio, "value", path, sizeof path) == 0 &&
            access(path, F_OK) == 0)
            (void)hw_gpio_write(gpio, 0);
    }
    release_motor_lock();
    return -1;
}

static int init_sonar(const struct gpio_map *gpios)
{
    if (sonar_init(gpios) < 0) return -1;
    sonar_ready = 1;
    return 0;
}

static void close_motors(void)
{
    if (motors_ready && robot_stop() < 0)
        fputs("Warning: software shutdown did not fully stop the motor outputs.\n", stderr);
    motors_ready = 0;
    release_motor_lock();
}

static void close_sonar(void)
{
    if (sonar_ready) sonar_close();
    sonar_ready = 0;
}

int robot_init_motors(void)
{
    if (motors_ready) return 0;
    struct gpio_map gpios;
    if (prepare_subsystems(GPIO_GROUP_MOTORS, &gpios) < 0) return -1;
    if (init_motors(&gpios) < 0) return -1;
    puts("Motors ready and stopped.");
    return 0;
}

int robot_init_sonar(void)
{
    if (sonar_ready) return 0;
    struct gpio_map gpios;
    if (prepare_subsystems(GPIO_GROUP_SONAR, &gpios) < 0) return -1;
    if (init_sonar(&gpios) < 0) return -1;
    puts("Sonar ready.");
    return 0;
}

int robot_init(void)
{
    unsigned missing = 0;
    if (!motors_ready) missing |= GPIO_GROUP_MOTORS;
    if (!sonar_ready) missing |= GPIO_GROUP_SONAR;
    if (!encoders_ready()) missing |= GPIO_GROUP_ENCODERS;
    if (!missing) return 0;

    struct gpio_map gpios;
    if (prepare_subsystems(missing, &gpios) < 0) return -1;
    if ((missing & GPIO_GROUP_MOTORS) && init_motors(&gpios) < 0) return -1;
    if ((missing & GPIO_GROUP_SONAR) && init_sonar(&gpios) < 0) goto fail;
    if ((missing & GPIO_GROUP_ENCODERS) && encoders_init(&gpios) < 0) goto fail;
    puts("Robot ready. Motors initialized, sonar and encoders ready.");
    return 0;

fail:
    if (missing & GPIO_GROUP_MOTORS) close_motors();
    if (missing & GPIO_GROUP_SONAR) close_sonar();
    return -1;
}

void robot_close(void)
{
    close_motors();
    close_sonar();
    encoders_reset();
}
