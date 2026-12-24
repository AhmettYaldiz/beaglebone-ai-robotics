#include "robot.h"
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define OBSTACLE_THRESHOLD 25.0
#define CLEAR_THRESHOLD 30.0
#define MIN_DISTANCE 2.0
#define MAX_DISTANCE 400.0

#define MONITOR_SAMPLES 20
#define MONITOR_INTERVAL_MS 300

#define LED_RED_GPIO 75
#define LED_YELLOW_GPIO 74
#define LED_GREEN_GPIO 99
#define BUTTON_GPIO 190

#define BUTTON_PRESSED 1
#define BUTTON_RELEASED 0

#define DEBOUNCE_MS 50
#define POLL_INTERVAL_MS 10
#define SONAR_INTERVAL_MS 150
#define MAX_SENSOR_FAILURES 3

/* Autonomous movement configuration (calibrate on floor after tests) */
#define FORWARD_PWM_PERCENT 70 
#define TURN_PWM_PERCENT 75
#define TURN_DURATION_MS 300
#define FORWARD_RIGHT_PWM_PERCENT 70
#define FORWARD_LEFT_PWM_PERCENT 59

static volatile sig_atomic_t interrupted;

typedef enum {
    ACTION_STOP,
    ACTION_FORWARD,
    ACTION_AVOID
} robot_action_t;

typedef enum {
    STATE_STOP,
    STATE_FORWARD,
    STATE_TURN,
    STATE_MEASURE
} robot_state_t;

typedef struct {
    int number;
    int owned;
    int ready;
} gpio_pin_t;

static gpio_pin_t red_led = {LED_RED_GPIO, 0, 0};
static gpio_pin_t yellow_led = {LED_YELLOW_GPIO, 0, 0};
static gpio_pin_t green_led = {LED_GREEN_GPIO, 0, 0};
static gpio_pin_t button_pin = {BUTTON_GPIO, 0, 0};

static void handle_signal(int sig)
{
    (void)sig;
    interrupted = 1;
}

static void sleep_ms(unsigned ms)
{
    struct timespec ts = {
        (time_t)(ms / 1000),
        (long)(ms % 1000) * 1000000L
    };

    while (!interrupted && nanosleep(&ts, &ts) != 0) {
        if (errno != EINTR)
            break;
    }
}

static long long monotonic_ms(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return -1;

    return (long long)ts.tv_sec * 1000
        + ts.tv_nsec / 1000000;
}

static int install_signal_handlers(void)
{
    struct sigaction sa = {
        .sa_handler = handle_signal
    };

    if (sigemptyset(&sa.sa_mask) < 0 ||
        sigaction(SIGINT, &sa, NULL) < 0 ||
        sigaction(SIGTERM, &sa, NULL) < 0) {

        perror("Signal handlers");
        return -1;
    }

    return 0;
}

/* GPIO functions */

static int write_text(const char *path, const char *value)
{
    FILE *file = fopen(path, "w");

    if (file == NULL)
        return -1;

    int result = fputs(value, file);

    if (fclose(file) != 0)
        return -1;

    return result == EOF ? -1 : 0;
}

static int gpio_prepare(gpio_pin_t *pin, int output)
{
    char path[128];
    char number[16];

    snprintf(path, sizeof path,
            "/sys/class/gpio/gpio%d",
            pin->number);

    if (access(path, F_OK) == 0) {
        fprintf(stderr,
                "GPIO %d already exported; refusing to take ownership.\n",
                pin->number);
        return -1;
    }

    snprintf(number, sizeof number, "%d", pin->number);

    if (write_text("/sys/class/gpio/export", number) != 0) {
        perror("GPIO export");
        return -1;
    }

    pin->owned = 1;

    snprintf(path, sizeof path,
            "/sys/class/gpio/gpio%d/direction",
            pin->number);

    for (int i = 0; i < 50 && !interrupted; i++) {
        if (access(path, F_OK) == 0)
            break;

        sleep_ms(10);
    }

    if (interrupted)
        return -1;

    if (write_text(path, output ? "low" : "in") != 0) {
        perror("GPIO direction");
        return -1;
    }

    pin->ready = 1;

    printf("GPIO %d ready (%s)\n",
        pin->number,
        output ? "OUTPUT" : "INPUT");

    return 0;
}

static int gpio_write(gpio_pin_t *pin, int value)
{
    char path[128];

    if (!pin->ready)
        return -1;

    snprintf(path, sizeof path,
            "/sys/class/gpio/gpio%d/value",
            pin->number);

    return write_text(path, value ? "1" : "0");
}

static int gpio_read(gpio_pin_t *pin)
{
    char path[128];

    if (!pin->ready)
        return -1;

    snprintf(path, sizeof path,
            "/sys/class/gpio/gpio%d/value",
            pin->number);

    FILE *file = fopen(path, "r");

    if (file == NULL)
        return -1;

    int value = fgetc(file);

    fclose(file);

    if (value == '0')
        return 0;

    if (value == '1')
        return 1;

    return -1;
}

static void gpio_release(gpio_pin_t *pin, int output)
{
    char number[16];

    if (pin->ready && output) {
        if (gpio_write(pin, 0) != 0)
            fprintf(stderr, "GPIO %d cleanup failed\n",
                    pin->number);
    }

    if (pin->owned) {
        snprintf(number, sizeof number,
                "%d", pin->number);

        if (write_text("/sys/class/gpio/unexport",
                    number) != 0) {
            fprintf(stderr, "GPIO %d unexport failed\n",
                    pin->number);
        }
    }

    pin->ready = 0;
    pin->owned = 0;
}

/* Panel functions */

static void panel_close(void)
{
    gpio_release(&red_led, 1);
    gpio_release(&yellow_led, 1);
    gpio_release(&green_led, 1);
    gpio_release(&button_pin, 0);
}

static int panel_init(void)
{
    if (gpio_prepare(&red_led, 1) != 0 ||
        gpio_prepare(&yellow_led, 1) != 0 ||
        gpio_prepare(&green_led, 1) != 0 ||
        gpio_prepare(&button_pin, 0) != 0) {

        panel_close();
        return -1;
    }

    return 0;
}

static int panel_set_leds(int red, int yellow, int green)
{
    int result = 0;

    if (gpio_write(&red_led, 0) != 0)
        result = -1;

    if (gpio_write(&yellow_led, 0) != 0)
        result = -1;

    if (gpio_write(&green_led, 0) != 0)
        result = -1;

    if (result != 0)
        return -1;

    if (red && gpio_write(&red_led, 1) != 0)
        return -1;

    if (yellow && gpio_write(&yellow_led, 1) != 0)
        return -1;

    if (green && gpio_write(&green_led, 1) != 0)
        return -1;

    return 0;
}

static int panel_show_state(robot_state_t state)
{
    switch (state) {
        case STATE_STOP:
            return panel_set_leds(1, 0, 0);

        case STATE_FORWARD:
            return panel_set_leds(0, 0, 1);

        case STATE_TURN:
        case STATE_MEASURE:
            return panel_set_leds(0, 1, 0);

        default:
            return -1;
    }
}

/* Decision algorithm */

static robot_action_t decide_action(double cm)
{
    if (!isfinite(cm) ||
        cm < MIN_DISTANCE ||
        cm > MAX_DISTANCE) {

        return ACTION_STOP;
    }

    if (cm <= OBSTACLE_THRESHOLD)
        return ACTION_AVOID;

    return ACTION_FORWARD;
}

static robot_action_t decide_action_hysteresis(
    double distance, robot_state_t state)
{
    robot_action_t action = decide_action(distance);

    if (action == ACTION_STOP)
        return ACTION_STOP;

    if ((state == STATE_TURN ||
        state == STATE_MEASURE) &&
        distance < CLEAR_THRESHOLD) {

        return ACTION_AVOID;
    }

    return action;
}

static const char *action_name(robot_action_t action)
{
    switch (action) {
        case ACTION_STOP:
            return "STOP";

        case ACTION_FORWARD:
            return "FORWARD";

        case ACTION_AVOID:
            return "STOP / TURN";

        default:
            return "UNKNOWN";
    }
}

static const char *state_name(robot_state_t state)
{
    switch (state) {
        case STATE_STOP:
            return "STOP";

        case STATE_FORWARD:
            return "FORWARD";

        case STATE_TURN:
            return "TURN";

        case STATE_MEASURE:
            return "MEASURE";

        default:
            return "UNKNOWN";
    }
}

static robot_state_t next_state(robot_state_t state,
                                robot_action_t action)
{
    if (action == ACTION_STOP)
        return STATE_STOP;

    if (state == STATE_TURN)
        return STATE_MEASURE;

    if (action == ACTION_AVOID)
        return STATE_TURN;

    return STATE_FORWARD;
}

static const char *movement_request(robot_state_t state)
{
    switch (state) {
        case STATE_FORWARD:
            return "FORWARD";

        case STATE_TURN:
            return "TURN";

        case STATE_MEASURE:
        case STATE_STOP:
        default:
            return "STOP";
    }
}

/* Non-blocking turn: TURN ends when its deadline passes. */
static robot_state_t update_turn_state(
    robot_state_t state,
    long long now,
    long long turn_deadline,
    int enabled)
{
    if (!enabled || interrupted)
        return STATE_STOP;

    if (now < 0)
        return STATE_STOP;

    if (state == STATE_TURN &&
        now >= turn_deadline)
        return STATE_MEASURE;

    return state;
}

/* Starts the motion for a state. It never sleeps, so the main loop keeps
 * polling the button and Ctrl+C while the robot is turning. */
static int apply_state_motors(robot_state_t state)
{
        if (state == STATE_FORWARD) {
        if (robot_set_motor(MOTOR_RIGHT, MOTOR_FORWARD,
                            FORWARD_RIGHT_PWM_PERCENT) != 0 ||
            robot_set_motor(MOTOR_LEFT, MOTOR_FORWARD,
                            FORWARD_LEFT_PWM_PERCENT) != 0)
            return -1;
        return 0;
    }

    if (state == STATE_TURN) {
        if (TURN_PWM_PERCENT <= 0)
            return robot_stop();
        return robot_turn_right((unsigned)TURN_PWM_PERCENT);
    }

    return robot_stop();
}

/* Sonar read that tolerates out-of-range values.
 * robot_read_distance_cm() returns -1 with errno == ERANGE when the distance
 * is below 2 cm or above 400 cm, but it still writes the value. In that case
 * the sensor works, so clamp the value instead of treating it as a failure. */
static int read_distance_tolerant(double *out)
{
    double d = NAN;

    errno = 0;
    int rc = robot_read_distance_cm(&d);

    if (rc != 0 && errno == ERANGE && isfinite(d)) {
        d = d > MAX_DISTANCE ? MAX_DISTANCE : MIN_DISTANCE;
        rc = 0;
    }

    if (rc == 0)
        *out = d;

    return rc;
}

/* Panel monitoring + autonomous motor control */

static int panel_monitor(void)
{
    int enabled = 0;
    int result = 0;
    int sensor_failures = 0;

    robot_state_t state = STATE_STOP;
    robot_state_t applied_state = STATE_STOP;

    if (panel_init() != 0)
        return -1;

    if (robot_init_motors() != 0) {
        panel_close();
        return -1;
    }

    if (robot_stop() != 0 || panel_show_state(STATE_STOP) != 0) {
        robot_close();
        panel_close();
        return -1;
    }

    int stable_button = gpio_read(&button_pin);

    if (stable_button < 0) {
        robot_stop();
        robot_close();
        panel_close();
        return -1;
    }

    int raw_button = stable_button;

    long long changed_at = monotonic_ms();
    long long next_measurement = 0;
    long long turn_deadline = 0;

    if (changed_at < 0) {
        robot_stop();
        robot_close();
        panel_close();
        return -1;
    }

    puts("=== REAL ROBOT PANEL & AUTONOMOUS DRIVE ===");
    puts("RED: Standby / Stop");
    puts("YELLOW: Turn / Measure");
    puts("GREEN: Forward");
    puts("Press button to enable or disable autonomous run.");
    puts("Press Ctrl+C to exit.");
    puts("State: STOP");

    while (!interrupted) {
        long long now = monotonic_ms();

        if (now < 0) {
            result = -1;
            break;
        }

        /* Button with debounce */
        int reading = gpio_read(&button_pin);

        if (reading < 0) {
            fprintf(stderr, "Button read error\n");
            result = -1;
            break;
        }

        if (reading != raw_button) {
            raw_button = reading;
            changed_at = now;
        }

        if (raw_button != stable_button &&
            now - changed_at >= DEBOUNCE_MS) {

            stable_button = raw_button;

            if (stable_button == BUTTON_PRESSED) {
                enabled = !enabled;

                if (enabled) {
                    puts("Autonomous mode enabled");
                    state = STATE_MEASURE;
                    next_measurement = 0;
                    sensor_failures = 0;
                } else {
                    puts("Autonomous mode disabled");
                    state = STATE_STOP;
                }
            }
        }

        if (!enabled) {
            state = STATE_STOP;
        } else {
            /* Finish the turn when its deadline passes, then measure now. */
            robot_state_t before = state;

            state = update_turn_state(state, now, turn_deadline, enabled);

            if (before == STATE_TURN && state == STATE_MEASURE)
                next_measurement = 0;

            /* No measurement while turning. */
            if (state != STATE_TURN && now >= next_measurement) {
                double distance;

                if (read_distance_tolerant(&distance) != 0) {
                    sensor_failures++;
                    fprintf(stderr, "Sensor error (%d/%d)\n",
                            sensor_failures, MAX_SENSOR_FAILURES);

                    if (sensor_failures >= MAX_SENSOR_FAILURES) {
                        fprintf(stderr,
                                "Too many sensor errors, stopping.\n");
                        enabled = 0;
                        state = STATE_STOP;
                    }
                    /* Otherwise keep the current state and retry. */
                } else {
                    sensor_failures = 0;

                    robot_action_t action =
                        decide_action_hysteresis(distance, state);

                    switch (action) {
                        case ACTION_STOP:
                            enabled = 0;
                            state = STATE_STOP;
                            break;

                        case ACTION_AVOID:
                            state = STATE_TURN;
                            turn_deadline = now + TURN_DURATION_MS;
                            break;

                        case ACTION_FORWARD:
                            state = STATE_FORWARD;
                            break;
                    }

                    printf("Distance: %.1f cm | State: %s | Request: %s\n",
                        distance,
                        state_name(state),
                        movement_request(state));
                }

                next_measurement = monotonic_ms();

                if (next_measurement < 0) {
                    result = -1;
                    break;
                }

                next_measurement += SONAR_INTERVAL_MS;
            }
        }

        if (state != applied_state) {
            if (apply_state_motors(state) != 0) {
                fprintf(stderr, "Motor update error\n");
                result = -1;
                break;
            }

            if (panel_show_state(state) != 0) {
                fprintf(stderr, "LED update error\n");
                result = -1;
                break;
            }

            applied_state = state;
        }

        sleep_ms(POLL_INTERVAL_MS);
    }

    robot_stop();
    robot_close();
    panel_close();

    puts("Panel monitoring finished.");

    return result;
}

/* Sonar demonstration */

static int sonar_demo(void)
{
    int valid_readings = 0;

    for (int i = 0; i < 5 && !interrupted; i++) {
        double cm;

        if (robot_read_distance_cm(&cm) == 0) {
            printf("Measurement %d: %.1f cm\n",
                i + 1, cm);

            valid_readings++;
        } else {
            fprintf(stderr,
                    "Measurement %d: invalid echo or timeout.\n",
                    i + 1);
        }

        sleep_ms(150);
    }

    return valid_readings > 0 ? 0 : -1;
}

/* Motor demonstration (wheels raised) */

static int motor_demo(unsigned duty)
{
    printf("Testing right motor: forward at %u%% duty for 0.7 s\n", duty);
    if (interrupted)
        return -1;
    if (robot_set_motor(MOTOR_RIGHT, MOTOR_FORWARD, duty) < 0)
        return -1;
    sleep_ms(700);
    if (robot_stop() < 0 || interrupted)
        return -1;
    sleep_ms(300);

    printf("Testing left motor: forward at %u%% duty for 0.7 s\n", duty);
    if (interrupted)
        return -1;
    if (robot_set_motor(MOTOR_LEFT, MOTOR_FORWARD, duty) < 0)
        return -1;
    sleep_ms(700);
    if (robot_stop() < 0 || interrupted)
        return -1;

    puts("Test complete. Both motors stopped.");
    return 0;
}

/* Encoder demonstration */

static int encoders_demo(void)
{
    unsigned right_count = 0;
    unsigned left_count = 0;

    puts("Counting encoder transitions for 2 seconds.");

    if (robot_count_encoder_transitions(
            2000, &right_count, &left_count) < 0) {

        return -1;
    }

    printf("Right encoder: %u transitions\n",
        right_count);

    printf("Left encoder: %u transitions\n",
        left_count);

    return 0;
}

/* Autonomous simulation */

static int autonomous_simulation(void)
{
    const double distances[] = {
        100.0, 60.0, 30.0, 20.0,
        10.0, -1.0, 80.0
    };

    robot_state_t state = STATE_MEASURE;

    puts("Autonomous obstacle avoidance simulation");

    for (size_t i = 0;
        i < sizeof distances / sizeof distances[0]
        && !interrupted;
        i++) {

        robot_action_t action =
            decide_action(distances[i]);

        state = next_state(state, action);

        printf("Distance: %6.1f cm | Action: %-12s | State: %s\n",
            distances[i],
            action_name(action),
            state_name(state));
    }

    puts("Simulation finished.");

    return interrupted ? -1 : 0;
}

/* Real sonar monitor */

static int obstacle_monitor(void)
{
    robot_state_t state = STATE_MEASURE;
    int valid_readings = 0;

    puts("Real sonar monitoring");
    puts("Motor outputs are not activated.");

    for (int i = 0;
        i < MONITOR_SAMPLES && !interrupted;
        i++) {

        double cm;

        if (robot_read_distance_cm(&cm) != 0) {
            state = STATE_STOP;

            printf("Measurement %02d: Sensor error -> STOP\n",
                i + 1);
        } else {
            robot_action_t action = decide_action(cm);

            state = next_state(state, action);

            if (action != ACTION_STOP)
                valid_readings++;

            printf("Measurement %02d: %6.1f cm | %-12s | %s\n",
                i + 1,
                cm,
                action_name(action),
                state_name(state));
        }

        sleep_ms(MONITOR_INTERVAL_MS);
    }

    printf("Valid measurements: %d\n", valid_readings);

    return valid_readings > 0 && !interrupted ? 0 : -1;
}

/* Decision tests */

static int test_decisions(void)
{
    const struct {
        double distance;
        robot_action_t expected;
    } tests[] = {
        {-1.0, ACTION_STOP},
        {0.0, ACTION_STOP},
        {1.9, ACTION_STOP},
        {2.0, ACTION_AVOID},
        {10.0, ACTION_AVOID},
        {25.0, ACTION_AVOID},
        {25.1, ACTION_FORWARD},
        {26.0, ACTION_FORWARD},
        {100.0, ACTION_FORWARD},
        {400.0, ACTION_FORWARD},
        {401.0, ACTION_STOP},
        {NAN, ACTION_STOP},
        {INFINITY, ACTION_STOP}
    };

    unsigned passed = 0;
    size_t total = sizeof tests / sizeof tests[0];

    puts("Decision algorithm tests");

    for (size_t i = 0; i < total; i++) {
        robot_action_t result =
            decide_action(tests[i].distance);

        int ok = result == tests[i].expected;

        printf("%6.1f cm -> %-12s [%s]\n",
            tests[i].distance,
            action_name(result),
            ok ? "PASS" : "FAIL");

        if (ok)
            passed++;
    }

    printf("Result: %u/%zu tests passed.\n",
        passed, total);

    return passed == total ? 0 : 1;
}

/* State transition tests */

static int test_states(void)
{
    const struct {
        robot_state_t current;
        robot_action_t action;
        robot_state_t expected;
    } tests[] = {
        {STATE_MEASURE, ACTION_FORWARD, STATE_FORWARD},
        {STATE_FORWARD, ACTION_FORWARD, STATE_FORWARD},
        {STATE_FORWARD, ACTION_AVOID, STATE_TURN},
        {STATE_TURN, ACTION_AVOID, STATE_MEASURE},
        {STATE_MEASURE, ACTION_AVOID, STATE_TURN},
        {STATE_TURN, ACTION_FORWARD, STATE_MEASURE},
        {STATE_MEASURE, ACTION_FORWARD, STATE_FORWARD},
        {STATE_FORWARD, ACTION_STOP, STATE_STOP},
        {STATE_TURN, ACTION_STOP, STATE_STOP},
        {STATE_MEASURE, ACTION_STOP, STATE_STOP},
        {STATE_STOP, ACTION_STOP, STATE_STOP}
    };

    unsigned passed = 0;
    size_t total = sizeof tests / sizeof tests[0];

    puts("State transition tests");

    for (size_t i = 0; i < total; i++) {
        robot_state_t result =
            next_state(tests[i].current, tests[i].action);

        int ok = result == tests[i].expected;

        printf("%-8s + %-12s -> %-8s [%s]\n",
            state_name(tests[i].current),
            action_name(tests[i].action),
            state_name(result),
            ok ? "PASS" : "FAIL");

        if (ok)
            passed++;
    }

    printf("Result: %u/%zu tests passed.\n",
        passed, total);

    return passed == total ? 0 : 1;
}

static int test_hysteresis(void)
{
    const struct {
        double distance;
        robot_state_t state;
        robot_action_t expected;
    } tests[] = {
        {20.0, STATE_FORWARD, ACTION_AVOID},
        {25.0, STATE_FORWARD, ACTION_AVOID},
        {27.0, STATE_FORWARD, ACTION_FORWARD},
        {27.0, STATE_TURN, ACTION_AVOID},
        {29.9, STATE_TURN, ACTION_AVOID},
        {30.0, STATE_TURN, ACTION_FORWARD},
        {35.0, STATE_TURN, ACTION_FORWARD},
        {27.0, STATE_MEASURE, ACTION_AVOID},
        {30.0, STATE_MEASURE, ACTION_FORWARD},
        {-1.0, STATE_FORWARD, ACTION_STOP},
        {NAN, STATE_TURN, ACTION_STOP},
        {401.0, STATE_TURN, ACTION_STOP}
    };

    unsigned passed = 0;
    size_t total = sizeof tests / sizeof tests[0];

    puts("Hysteresis algorithm tests");

    for (size_t i = 0; i < total; i++) {
        robot_action_t result =
            decide_action_hysteresis(
                tests[i].distance,
                tests[i].state);

        int ok = result == tests[i].expected;

        printf("%6.1f cm | %-8s -> %-12s [%s]\n",
            tests[i].distance,
            state_name(tests[i].state),
            action_name(result),
            ok ? "PASS" : "FAIL");

        if (ok)
            passed++;
    }

    printf("Result: %u/%zu tests passed.\n",
        passed, total);

    return passed == total ? 0 : 1;
}

static int test_all(void)
{
    int decisions = test_decisions();

    puts("");

    int states = test_states();

    puts("");

    int hysteresis = test_hysteresis();

    puts("");

    if (decisions == 0 &&
        states == 0 &&
        hysteresis == 0) {

        puts("ALL SOFTWARE TESTS PASSED");
        return 0;
    }

    puts("SOFTWARE TEST FAILURE");

    return 1;
}

/* Virtual panel demonstration */

static int panel_demo(void)
{
    const struct {
        int press;
        double distance;
    } samples[] = {
        {0, 80},
        {1, 80},
        {0, 15},
        {0, 10},
        {0, -1},
        {1, 80},
        {0, 80},
        {1, 80},
        {0, 80}
    };

    int enabled = 0;
    robot_state_t state = STATE_STOP;

    puts("Virtual panel (no hardware outputs)");

    for (size_t i = 0;
        i < sizeof samples / sizeof samples[0]
        && !interrupted;
        i++) {

        if (samples[i].press)
            enabled = !enabled;

        robot_action_t action =
            decide_action(samples[i].distance);

        if (action == ACTION_STOP)
            enabled = 0;

        state = enabled
            ? next_state(state, action)
            : STATE_STOP;

        int red = state == STATE_STOP;

        int yellow =
            state == STATE_TURN ||
            state == STATE_MEASURE;

        int green = state == STATE_FORWARD;

        printf(
            "Button=%d | Enabled=%d | State=%s | "
            "RED=%d YELLOW=%d GREEN=%d\n",
            samples[i].press,
            enabled,
            state_name(state),
            red,
            yellow,
            green
        );
    }

    puts("Panel simulation finished.");

    return interrupted ? 1 : 0;
}

/* Help */

static void print_help(const char *name)
{
    printf("Usage: %s OPTION\n\n", name);

    puts("  --status          Read GPIO and PWM status.");
    puts("  --sonar           Take five sonar measurements.");
    puts("  --encoders        Count encoder transitions.");
    puts("  --motor-demo --wheels-raised [duty]  Spin each motor 0.7 s (default 40%).");
    puts("  --simulate        Simulate obstacle avoidance.");
    puts("  --monitor         Monitor real sonar measurements.");
    puts("  --panel-demo      Simulate LEDs and button (no GPIO).");
    puts("  --panel           Real LEDs, button and sonar + drive.");
    puts("  --test-decisions  Test decision algorithm.");
    puts("  --test-states     Test state transitions.");
    puts("  --test-all        Run all software tests.");
    puts("  --help            Show this help.");
}

/* Main program */

int main(int argc, char **argv)
{
    if (argc == 1 ||
        (argc == 2 && strcmp(argv[1], "--help") == 0)) {

        print_help(argv[0]);
        return 0;
    }

    if (install_signal_handlers() != 0)
        return 1;

    if (argc == 2) {
        const char *option = argv[1];

        if (strcmp(option, "--status") == 0)
            return robot_status() == 0 ? 0 : 1;

        if (strcmp(option, "--panel-demo") == 0)
            return panel_demo();

        if (strcmp(option, "--simulate") == 0)
            return autonomous_simulation();

        if (strcmp(option, "--test-decisions") == 0)
            return test_decisions();

        if (strcmp(option, "--test-states") == 0)
            return test_states();

        if (strcmp(option, "--test-all") == 0)
            return test_all();

        if (strcmp(option, "--panel") == 0 ||
            strcmp(option, "--sonar") == 0 ||
            strcmp(option, "--monitor") == 0) {

            if (robot_init_sonar() != 0)
                return 1;

            int rc;

            if (strcmp(option, "--panel") == 0)
                rc = panel_monitor();
            else if (strcmp(option, "--monitor") == 0)
                rc = obstacle_monitor();
            else
                rc = sonar_demo();

            robot_close();

            return rc == 0 ? 0 : 1;
        }

        if (strcmp(option, "--encoders") == 0) {
            if (robot_init_encoders() != 0)
                return 1;

            int rc = encoders_demo();

            robot_close();

            return rc == 0 && !interrupted ? 0 : 1;
        }
    }

    if (argc >= 2 &&
        strcmp(argv[1], "--motor-demo") == 0) {

        if ((argc != 3 && argc != 4) ||
            strcmp(argv[2], "--wheels-raised") != 0) {

            return 2;
        }

        unsigned duty = 40;

        if (argc == 4) {
            duty = (unsigned)strtoul(argv[3], NULL, 10);

            if (duty == 0 || duty > 100)
                return 2;
        }

        if (!isatty(STDIN_FILENO)) {
            fprintf(stderr,
                    "An interactive terminal (TTY) is required.\n");

            return 1;
        }

        if (robot_init_motors() != 0)
            return 1;

        printf("Wheels raised? Connect motor power, then type YES: ");
        fflush(stdout);

        char answer[8];
        int rc = 1;

        if (!interrupted &&
            fgets(answer, sizeof answer, stdin) &&
            strcmp(answer, "YES\n") == 0) {

            rc = motor_demo(duty) == 0 ? 0 : 1;
        }

        robot_stop();
        robot_close();

        return interrupted ? 1 : rc;
    }

    print_help(argv[0]);

    return 2;
}