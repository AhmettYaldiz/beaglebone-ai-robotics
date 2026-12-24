#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>

/* Teaching API for the BeagleBone AI robot with an L298N, HC-SR04 and encoders.
 * Targets Debian 10, kernel 4.14, with GPIO and PWM through sysfs.
 * Functions that return a status use 0 for success and -1 for failure.
 * Disconnect motor power before initialization. The Device Tree is configured separately.
 */

typedef enum { MOTOR_RIGHT = 0, MOTOR_LEFT = 1 } motor_t;
typedef enum { MOTOR_REVERSE = -1, MOTOR_STOPPED = 0, MOTOR_FORWARD = 1 } motor_direction_t;

/* Read-only diagnostics for GPIO and PWM. */
int robot_status(void);

/* Initializes the motors, sonar, and encoders. Previously initialized
 * subsystems are reused. Keep motor power disconnected when initializing motors.
 */
int robot_init(void);

/* Independent initialization for each subsystem.
 * Motor setup configures both eHRPWM3 channels at 1 kHz and leaves them disabled.
 * Keep motor power disconnected during motor setup.
 */
int robot_init_motors(void);
int robot_init_sonar(void);
/* Configures both encoder inputs for rising and falling edge events. */
int robot_init_encoders(void);

/* Stops the motors and closes the sonar descriptors. Close any continuous
 * encoder counters separately. GPIO and PWM remain exported.
 */
void robot_close(void);

/* Individual motor control. duty_percent is 0–100. Use 0 or MOTOR_STOPPED to stop. */
int robot_set_motor(motor_t motor, motor_direction_t direction, unsigned duty_percent);
/* Requires robot_init_motors() or robot_init(). */
int robot_stop(void);

/* Movement commands for both motors. */
int robot_move_forward(unsigned duty_percent);
int robot_move_backward(unsigned duty_percent);
int robot_turn_right(unsigned duty_percent);
int robot_turn_left(unsigned duty_percent);

/* HC-SR04 sonar. Returns the distance in centimeters through the output argument.
 * Uses a busy wait with a timeout. Sysfs timing is approximate.
 */
int robot_read_distance_cm(double *cm);

/* Counts level changes on P9.25 (right, GPIO6 line 17)
 * and P9.18a (left, GPIO7 line 16).
 * Initializes the encoder inputs on first use if needed.
 * Calibrate the number of transitions per notch or revolution.
 * Linux sysfs can miss fast pulses and has no real-time counting guarantee.
 */
int robot_count_encoder_transitions(unsigned duration_ms,
                                    unsigned *right_transitions,
                                    unsigned *left_transitions);

/* Continuous encoder counter. The caller owns the counter returned by open. */
typedef struct robot_encoder_counter robot_encoder_counter_t;

/* Opens both inputs and starts a new count from zero. On error, *counter is NULL. */
int robot_encoders_open(robot_encoder_counter_t **counter);

/* Waits up to timeout_ms for a notification and returns accumulated totals.
 * Zero checks for pending events immediately. Timeout without an event
 * is a successful update with unchanged totals. timeout_ms must fit in int.
 */
int robot_encoders_update(robot_encoder_counter_t *counter,
                          unsigned timeout_ms,
                          uint64_t *right_total,
                          uint64_t *left_total);

/* Closes the inputs and releases the counter. Accepts NULL. */
void robot_encoders_close(robot_encoder_counter_t *counter);

#endif
