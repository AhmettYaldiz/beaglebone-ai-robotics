#include "internal.h"
#include <errno.h>
#include <stdio.h>
#include <unistd.h>

int robot_set_motor(motor_t motor, motor_direction_t direction, unsigned duty_percent)
{
    if (!robot_motors_ready()) {
        fprintf(stderr, "Call robot_init_motors() or robot_init() before moving the motors.\n");
        errno = EPERM;
        return -1;
    }
    int channel, forward_gpio, reverse_gpio;
    if (motor == MOTOR_RIGHT) {
        channel = 0;
        forward_gpio = robot_motor_gpio(GPIO_IN2);
        reverse_gpio = robot_motor_gpio(GPIO_IN1);
    } else if (motor == MOTOR_LEFT) {
        channel = 1;
        forward_gpio = robot_motor_gpio(GPIO_IN3);
        reverse_gpio = robot_motor_gpio(GPIO_IN4);
    } else { errno = EINVAL; return -1; }
    if (direction != MOTOR_FORWARD && direction != MOTOR_REVERSE && direction != MOTOR_STOPPED) {
        errno = EINVAL; return -1;
    }
    if (duty_percent > 100) { errno = EINVAL; return -1; }

    /* Disable PWM before clearing the duty cycle and changing direction.
     * This prevents reversing the H-bridge while power is applied.
     */
    if (hw_pwm_enable(channel, 0) < 0 ||
        hw_pwm_duty(channel, 0) < 0 ||
        hw_gpio_write(forward_gpio, 0) < 0 ||
        hw_gpio_write(reverse_gpio, 0) < 0) {
        robot_stop();
        return -1;
    }
    if (direction == MOTOR_STOPPED || duty_percent == 0) return 0;

    usleep(2000); /* Brief pause before a possible direction reversal. */

    if (hw_gpio_write(direction == MOTOR_FORWARD ? forward_gpio : reverse_gpio, 1) < 0 ||
        hw_pwm_duty(channel, duty_percent) < 0 ||
        hw_pwm_enable(channel, 1) < 0) {
        robot_stop();
        return -1;
    }
    return 0;
}

int robot_stop(void)
{
    if (!robot_motors_ready()) {
        errno = EPERM;
        return -1;
    }
    /* Attempt to disable both PWM channels even if one operation fails. */
    int rc = hw_pwm_stop();
    for (size_t i = 0; i < MOTOR_DIRECTION_GPIO_COUNT; ++i) {
        if (hw_gpio_write(robot_motor_gpio(motor_direction_gpios[i]), 0) < 0) rc = -1;
    }
    return rc;
}

static int set_both_motors(motor_direction_t right_direction, motor_direction_t left_direction, unsigned duty_percent)
{
    /* robot_set_motor() already attempts to stop both motors if a write fails. */
    if (robot_set_motor(MOTOR_RIGHT, right_direction, duty_percent) < 0) return -1;
    return robot_set_motor(MOTOR_LEFT, left_direction, duty_percent);
}

int robot_move_forward(unsigned duty_percent)
{
    return set_both_motors(MOTOR_FORWARD, MOTOR_FORWARD, duty_percent);
}

int robot_move_backward(unsigned duty_percent)
{
    return set_both_motors(MOTOR_REVERSE, MOTOR_REVERSE, duty_percent);
}

int robot_turn_right(unsigned duty_percent)
{
    return set_both_motors(MOTOR_REVERSE, MOTOR_FORWARD, duty_percent);
}

int robot_turn_left(unsigned duty_percent)
{
    return set_both_motors(MOTOR_FORWARD, MOTOR_REVERSE, duty_percent);
}
