#ifndef INTERNAL_H
#define INTERNAL_H

#include <stddef.h>
#include "robot.h"

enum gpio_signal {
    GPIO_IN1, GPIO_IN2, GPIO_IN3, GPIO_IN4,
    GPIO_TRIG, GPIO_ECHO, GPIO_ENC_RIGHT, GPIO_ENC_LEFT,
    GPIO_SIGNAL_COUNT
};

enum gpio_group {
    GPIO_GROUP_MOTORS = 1,
    GPIO_GROUP_SONAR = 2,
    GPIO_GROUP_ENCODERS = 4,
    GPIO_GROUP_ALL = GPIO_GROUP_MOTORS | GPIO_GROUP_SONAR | GPIO_GROUP_ENCODERS
};

struct gpio_map {
    int numbers[GPIO_SIGNAL_COUNT];
};

enum { MOTOR_DIRECTION_GPIO_COUNT = 4 };
extern const enum gpio_signal motor_direction_gpios[MOTOR_DIRECTION_GPIO_COUNT];

#define PWM_PERIOD_NS 1000000UL /* 1 kHz, shared by both channels */

int hw_write(const char *path, const char *value);
int hw_read_ulong(const char *path, unsigned long *value);
int hw_gpio_export(int number);
int hw_gpio_set_direction(int number, const char *direction);
int hw_gpio_write(int number, int value);
int hw_gpio_open(int number);
int hw_gpio_read_fd(int fd, int *value);
int hw_gpio_path(int number, const char *attribute, char *dest, size_t size);
int hw_gpio_init_motors(const struct gpio_map *gpios);
int hw_gpio_resolve(unsigned groups, struct gpio_map *gpios);
int robot_motors_ready(void);
int robot_motor_gpio(enum gpio_signal signal);
int hw_pwm_init(void);
int hw_pwm_duty(int channel, unsigned duty_percent);
int hw_pwm_enable(int channel, int active);
int hw_pwm_stop(void);
/* On failure all sonar descriptors are closed. */
int sonar_init(const struct gpio_map *gpios);
void sonar_close(void);
int encoders_ready(void);
int encoders_init(const struct gpio_map *gpios);
void encoders_reset(void);

#endif
