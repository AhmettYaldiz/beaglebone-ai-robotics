#include "internal.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <unistd.h>

#ifndef ROBOT_SYSFS_ROOT
#define ROBOT_SYSFS_ROOT "/sys"
#endif
#define GPIO_SYSFS_DIR ROBOT_SYSFS_ROOT "/class/gpio"
#define PWM_SYSFS_DIR ROBOT_SYSFS_ROOT "/class/pwm"

#define SYSFS_WAIT_ATTEMPTS 50
#define PATH_SIZE 512
#define CHIP_PATH_SIZE 256

static char pwm_chip[CHIP_PATH_SIZE];
static char pwm_channel_paths[2][PATH_SIZE];
static unsigned pwm_chip_num;

int hw_write(const char *path, const char *value)
{
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd == -1) {
        fprintf(stderr, "Could not open %s: %s\n", path, strerror(errno));
        return -1;
    }
    size_t n = strlen(value), total = 0;
    while (total < n) {
        ssize_t rc = write(fd, value + total, n - total);
        if (rc < 0 && errno == EINTR) continue;
        if (rc <= 0) {
            fprintf(stderr, "Could not write '%s' to %s: %s\n",
                    value, path, rc == 0 ? "incomplete write" : strerror(errno));
            close(fd);
            return -1;
        }
        total += (size_t)rc;
    }
    if (close(fd) < 0) {
        fprintf(stderr, "Could not close %s: %s\n", path, strerror(errno));
        return -1;
    }
    return 0;
}

int hw_read_ulong(const char *path, unsigned long *value)
{
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char line[80];
    if (!fgets(line, sizeof line, f)) { fclose(f); return -1; }
    fclose(f);
    errno = 0;
    char *end;
    unsigned long n = strtoul(line, &end, 10);
    if (errno != 0 || end == line) return -1;
    while (isspace((unsigned char)*end)) ++end;
    if (*end != '\0') return -1;
    *value = n;
    return 0;
}

int hw_gpio_path(int number, const char *attribute, char *dest, size_t size)
{
    int n = snprintf(dest, size, GPIO_SYSFS_DIR "/gpio%d/%s", number, attribute);
    return n > 0 && (size_t)n < size ? 0 : -1;
}

int hw_gpio_export(int number)
{
    char direction[128], buf[32];
    snprintf(direction, sizeof direction, GPIO_SYSFS_DIR "/gpio%d", number);
    if (access(direction, F_OK) == 0) return 0;
    snprintf(buf, sizeof buf, "%d", number);
    if (hw_write(GPIO_SYSFS_DIR "/export", buf) < 0) return -1;
    for (int i = 0; i < SYSFS_WAIT_ATTEMPTS; ++i) {
        if (access(direction, F_OK) == 0) return 0;
        usleep(10000);
    }
    fprintf(stderr, "GPIO%d did not appear after export.\n", number);
    return -1;
}

int hw_gpio_set_direction(int number, const char *direction)
{
    char path[128];
    if (hw_gpio_path(number, "direction", path, sizeof path) < 0) return -1;
    return hw_write(path, direction);
}

int hw_gpio_write(int number, int value)
{
    char path[128];
    if (hw_gpio_path(number, "value", path, sizeof path) < 0) return -1;
    return hw_write(path, value ? "1" : "0");
}

int hw_gpio_open(int number)
{
    char path[128];
    if (hw_gpio_path(number, "value", path, sizeof path) < 0) return -1;
    return open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
}

int hw_gpio_read_fd(int fd, int *value)
{
    char buffer[16];
    if (lseek(fd, 0, SEEK_SET) < 0) return -1;
    ssize_t n;
    do { n = read(fd, buffer, sizeof buffer); }
    while (n < 0 && errno == EINTR);
    if (n <= 0 || (buffer[0] != '0' && buffer[0] != '1')) return -1;
    *value = buffer[0] - '0';
    return 0;
}

enum gpio_bank { GPIO_BANK_6, GPIO_BANK_7, GPIO_BANK_8, GPIO_BANK_COUNT };

static const struct {
    const char *name;
    const char *node;
    const char *device_component;
} gpio_banks[GPIO_BANK_COUNT] = {
    [GPIO_BANK_6] = {"GPIO6", "gpio@4805d000", "/4805d000.gpio/"},
    [GPIO_BANK_7] = {"GPIO7", "gpio@48051000", "/48051000.gpio/"},
    [GPIO_BANK_8] = {"GPIO8", "gpio@48053000", "/48053000.gpio/"}
};

static const struct gpio_pin {
    const char *name;
    const char *pin;
    enum gpio_bank bank;
    unsigned line;
    enum gpio_group group;
} gpio_pins[GPIO_SIGNAL_COUNT] = {
    [GPIO_IN1]       = {"IN1",       "P8.07",  GPIO_BANK_6,  5, GPIO_GROUP_MOTORS},
    [GPIO_IN2]       = {"IN2",       "P8.08",  GPIO_BANK_6,  6, GPIO_GROUP_MOTORS},
    [GPIO_IN3]       = {"IN3",       "P8.09",  GPIO_BANK_6, 18, GPIO_GROUP_MOTORS},
    [GPIO_IN4]       = {"IN4",       "P8.10",  GPIO_BANK_6,  4, GPIO_GROUP_MOTORS},
    [GPIO_TRIG]      = {"TRIG",      "P8.36a", GPIO_BANK_8, 10, GPIO_GROUP_SONAR},
    [GPIO_ECHO]      = {"ECHO",      "P9.17a", GPIO_BANK_7, 17, GPIO_GROUP_SONAR},
    [GPIO_ENC_RIGHT] = {"RIGHT ENC", "P9.25",  GPIO_BANK_6, 17, GPIO_GROUP_ENCODERS},
    [GPIO_ENC_LEFT]  = {"LEFT ENC",  "P9.18a", GPIO_BANK_7, 16, GPIO_GROUP_ENCODERS}
};

static int gpio_bank_for_chip(const char *chip)
{
    char path[PATH_SIZE];
    int size = snprintf(path, sizeof path, "%s/device/of_node", chip);
    char *node = size >= 0 && (size_t)size < sizeof path ? realpath(path, NULL) : NULL;
    if (node) {
        const char *name = strrchr(node, '/') + 1;
        for (int bank = 0; bank < GPIO_BANK_COUNT; ++bank) {
            if (strcmp(name, gpio_banks[bank].node) == 0) {
                free(node);
                return bank;
            }
        }
        free(node);
    }

    /* The platform-device path also identifies a bank without an of_node link. */
    char *device = realpath(chip, NULL);
    if (!device) return -1;
    int bank = 0;
    while (bank < GPIO_BANK_COUNT && !strstr(device, gpio_banks[bank].device_component)) {
        ++bank;
    }
    free(device);
    return bank < GPIO_BANK_COUNT ? bank : -1;
}

static int gpio_read_bank(const char *chip, unsigned long *base, unsigned long *line_count)
{
    char path[PATH_SIZE];
    int size = snprintf(path, sizeof path, "%s/base", chip);
    if (size < 0 || (size_t)size >= sizeof path || hw_read_ulong(path, base) < 0) return -1;
    size = snprintf(path, sizeof path, "%s/ngpio", chip);
    if (size < 0 || (size_t)size >= sizeof path || hw_read_ulong(path, line_count) < 0) return -1;
    return *base <= INT_MAX && *line_count > 0 && *line_count - 1 <= INT_MAX - *base ? 0 : -1;
}

int hw_gpio_resolve(unsigned groups, struct gpio_map *gpios)
{
    unsigned required_banks = 0;
    for (size_t i = 0; i < GPIO_SIGNAL_COUNT; ++i) {
        gpios->numbers[i] = -1;
        if (groups & gpio_pins[i].group) required_banks |= 1U << gpio_pins[i].bank;
    }

    glob_t paths = {0};
    if (glob(GPIO_SYSFS_DIR "/gpiochip*", 0, NULL, &paths) != 0) {
        globfree(&paths);
        fprintf(stderr, "Could not enumerate GPIO controllers in %s.\n", GPIO_SYSFS_DIR);
        return -1;
    }

    const char *chips[GPIO_BANK_COUNT] = {0};
    unsigned matches[GPIO_BANK_COUNT] = {0};
    for (size_t i = 0; i < paths.gl_pathc; ++i) {
        int bank = gpio_bank_for_chip(paths.gl_pathv[i]);
        if (bank >= 0 && (required_banks & (1U << bank))) {
            chips[bank] = paths.gl_pathv[i];
            ++matches[bank];
        }
    }

    int status = 0;
    for (int bank = 0; bank < GPIO_BANK_COUNT; ++bank) {
        if (!(required_banks & (1U << bank))) continue;
        const char *name = gpio_banks[bank].name;
        if (matches[bank] != 1) {
            fprintf(stderr, "%s (%s): %s.\n", name, gpio_banks[bank].node,
                    matches[bank] == 0 ? "controller not found" : "multiple matching controllers");
            status = -1;
            continue;
        }
        unsigned long base, line_count;
        if (gpio_read_bank(chips[bank], &base, &line_count) < 0) {
            fprintf(stderr, "%s: invalid or unreadable sysfs base/ngpio.\n", name);
            status = -1;
            continue;
        }
        for (size_t i = 0; i < GPIO_SIGNAL_COUNT; ++i) {
            const struct gpio_pin *pin = &gpio_pins[i];
            if ((int)pin->bank != bank || !(groups & pin->group)) continue;
            if (pin->line >= line_count) {
                fprintf(stderr, "%s (%s): line %u is outside %s.\n",
                        pin->name, pin->pin, pin->line, name);
                status = -1;
            } else {
                gpios->numbers[i] = (int)(base + pin->line);
            }
        }
    }
    globfree(&paths);
    return status;
}

const enum gpio_signal motor_direction_gpios[MOTOR_DIRECTION_GPIO_COUNT] = {
    GPIO_IN1, GPIO_IN2, GPIO_IN3, GPIO_IN4
};

int hw_gpio_init_motors(const struct gpio_map *gpios)
{
    for (size_t i = 0; i < MOTOR_DIRECTION_GPIO_COUNT; ++i) {
        int gpio = gpios->numbers[motor_direction_gpios[i]];
        if (hw_gpio_export(gpio) < 0 ||
            hw_gpio_set_direction(gpio, "low") < 0) return -1;
        char path[128];
        unsigned long value;
        if (hw_gpio_path(gpio, "value", path, sizeof path) < 0 ||
            hw_read_ulong(path, &value) < 0 || value != 0) {
            fprintf(stderr, "GPIO%d did not stay low after initialization.\n", gpio);
            return -1;
        }
    }
    return 0;
}

static int find_pwm_chip(void)
{
    glob_t paths = {0};
    if (glob(PWM_SYSFS_DIR "/pwmchip*", 0, NULL, &paths) != 0) return -1;
    pwm_chip[0] = '\0';
    for (size_t i = 0; i < paths.gl_pathc; ++i) {
        char *real = realpath(paths.gl_pathv[i], NULL);
        if (!real) continue;
        int is_ehrpwm3 = strstr(real, "/48442200.pwm") != NULL;
        free(real);
        if (!is_ehrpwm3) continue;
        snprintf(pwm_chip, sizeof pwm_chip, "%s", paths.gl_pathv[i]);
        char *n = strstr(strrchr(pwm_chip, '/') + 1, "pwmchip");
        if (n) pwm_chip_num = (unsigned)strtoul(n + 7, NULL, 10);
        break;
    }
    globfree(&paths);
    if (!pwm_chip[0]) {
        fprintf(stderr, "eHRPWM3 (48442200.pwm) was not found.\n");
        return -1;
    }
    return 0;
}

static int find_pwm_channel(int channel)
{
    char path[PATH_SIZE];
    snprintf(path, sizeof path, "%s/pwm-%u:%d", pwm_chip, pwm_chip_num, channel);
    if (access(path, F_OK) == 0) {
        snprintf(pwm_channel_paths[channel], PATH_SIZE, "%s", path);
        return 0;
    }
    snprintf(path, sizeof path, "%s/pwm%d", pwm_chip, channel);
    if (access(path, F_OK) == 0) {
        snprintf(pwm_channel_paths[channel], PATH_SIZE, "%s", path);
        return 0;
    }
    pwm_channel_paths[channel][0] = '\0';
    return -1;
}

static int pwm_export(int channel)
{
    if (find_pwm_channel(channel) == 0) return 0;
    char path[PATH_SIZE], n[20];
    snprintf(path, sizeof path, "%s/export", pwm_chip);
    snprintf(n, sizeof n, "%d", channel);
    if (hw_write(path, n) < 0) return -1;
    for (int i = 0; i < SYSFS_WAIT_ATTEMPTS; i++) {
        if (find_pwm_channel(channel) == 0) return 0;
        usleep(10000);
    }
    fprintf(stderr, "PWM%d did not appear in sysfs.\n", channel);
    return -1;
}

static int pwm_unexport(int channel)
{
    if (find_pwm_channel(channel) != 0) return 0;
    char path[PATH_SIZE], n[20];
    snprintf(path, sizeof path, "%s/unexport", pwm_chip);
    snprintf(n, sizeof n, "%d", channel);
    if (hw_write(path, n) < 0) return -1;
    for (int i = 0; i < SYSFS_WAIT_ATTEMPTS; ++i) {
        if (find_pwm_channel(channel) != 0) return 0;
        usleep(10000);
    }
    fprintf(stderr, "PWM%d is still exported after unexport.\n", channel);
    return -1;
}

static int pwm_attribute_path(int channel, const char *attribute, char *path, size_t size)
{
    if (channel < 0 || channel >= 2 || !pwm_channel_paths[channel][0]) {
        errno = EINVAL;
        return -1;
    }
    int length = snprintf(path, size, "%s/%s", pwm_channel_paths[channel], attribute);
    if (length < 0 || (size_t)length >= size) {
        errno = ENAMETOOLONG;
        return -1;
    }
    return 0;
}

static int pwm_write_attribute(int channel, const char *attribute, unsigned long value)
{
    char path[PATH_SIZE * 2], number[40];
    if (pwm_attribute_path(channel, attribute, path, sizeof path) < 0) return -1;
    snprintf(number, sizeof number, "%lu", value);
    return hw_write(path, number);
}

static int pwm_read_attribute(int channel, const char *attribute, unsigned long *value)
{
    char path[PATH_SIZE * 2];
    if (pwm_attribute_path(channel, attribute, path, sizeof path) < 0) return -1;
    return hw_read_ulong(path, value);
}

struct pwm_state {
    unsigned long period;
    unsigned long duty;
    unsigned long enabled;
};

static int pwm_read_state(int channel, struct pwm_state *state)
{
    if (pwm_read_attribute(channel, "period", &state->period) < 0 ||
        pwm_read_attribute(channel, "duty_cycle", &state->duty) < 0 ||
        pwm_read_attribute(channel, "enable", &state->enabled) < 0) {
        return -1;
    }
    return 0;
}

/* Kernel 4.14 sysfs reapplies the PWM state even when writing the existing
 * value. This can fail with EINVAL when period is zero. Skip redundant writes.
 */
static int pwm_write_if_changed(int channel, const char *attribute, unsigned long requested)
{
    unsigned long current;
    if (pwm_read_attribute(channel, attribute, &current) < 0) {
        fprintf(stderr, "Could not read PWM%d/%s\n", channel, attribute);
        return -1;
    }
    if (current == requested) return 0;
    return pwm_write_attribute(channel, attribute, requested);
}

int hw_pwm_enable(int channel, int active)
{
    return pwm_write_if_changed(channel, "enable", active ? 1UL : 0UL);
}

int hw_pwm_duty(int channel, unsigned duty_percent)
{
    if (duty_percent > 100) { errno = EINVAL; return -1; }
    unsigned long period = 0;
    if (pwm_read_attribute(channel, "period", &period) < 0 ||
        period != PWM_PERIOD_NS) {
        fprintf(stderr, "PWM%d is not configured for 1 kHz. Initialize the motors first.\n", channel);
        errno = EINVAL;
        return -1;
    }
    unsigned long ns = (PWM_PERIOD_NS * duty_percent) / 100;
    return pwm_write_if_changed(channel, "duty_cycle", ns);
}

int hw_pwm_stop(void)
{
    int ok = 0;
    /* Disable both outputs before reading or clearing either duty cycle. */
    for (int ch = 0; ch < 2; ++ch) {
        if (!pwm_channel_paths[ch][0]) continue;
        unsigned long enabled;
        if ((pwm_read_attribute(ch, "enable", &enabled) < 0 || enabled != 0) &&
            pwm_write_attribute(ch, "enable", 0) < 0) ok = -1;
    }

    for (int ch = 0; ch < 2; ++ch) {
        if (!pwm_channel_paths[ch][0]) continue;
        unsigned long period, duty;
        if (pwm_read_attribute(ch, "period", &period) < 0 ||
            pwm_read_attribute(ch, "duty_cycle", &duty) < 0) {
            fprintf(stderr, "Could not verify the period or duty cycle of PWM%d.\n", ch);
            ok = -1;
        } else if (duty != 0 &&
                   (period == 0 || pwm_write_attribute(ch, "duty_cycle", 0) < 0)) {
            ok = -1;
        }
    }
    return ok;
}

int hw_pwm_init(void)
{
    if (find_pwm_chip() < 0) return -1;
    unsigned long npwm;
    char path[PATH_SIZE];
    snprintf(path, sizeof path, "%s/npwm", pwm_chip);
    if (hw_read_ulong(path, &npwm) < 0 || npwm < 2) {
        fprintf(stderr, "eHRPWM3 must have at least two channels.\n");
        return -1;
    }
    printf("PWM controller: %s\n", pwm_chip);
    if (pwm_export(0) < 0 || pwm_export(1) < 0) return -1;

    /* Read the channel state first. Exported channels can have period=0.
     * Kernel 4.14 can reject enable=0 or duty=0 in that state.
     * Keep motor power disconnected during initialization.
     */
    int needs_period_update = 0;
    for (int ch = 0; ch < 2; ++ch) {
        struct pwm_state state;
        if (pwm_read_state(ch, &state) < 0) {
            fprintf(stderr, "Could not read PWM%d before setup.\n", ch);
            return -1;
        }
        printf("  PWM%d before setup: period=%lu duty=%lu enable=%lu\n",
               ch, state.period, state.duty, state.enabled);
        if (state.enabled && pwm_write_attribute(ch, "enable", 0) < 0) return -1;
        if (state.period != 0 && state.duty != 0 &&
            pwm_write_attribute(ch, "duty_cycle", 0) < 0) return -1;
        if (state.period != PWM_PERIOD_NS) needs_period_update = 1;
    }

    /* Both channels share a period on kernel 4.14. Changing one from 4,000 ns
     * while the other is requested can return EINVAL. Release both channels,
     * then export and configure each in turn. Ensure exclusive PWM access.
     */
    if (needs_period_update) {
        printf("Configuring both eHRPWM3 channels for 1 kHz...\n");
        if (pwm_unexport(0) < 0 || pwm_unexport(1) < 0) return -1;
        for (int ch = 0; ch < 2; ++ch) {
            if (pwm_export(ch) < 0 ||
                pwm_write_attribute(ch, "period", PWM_PERIOD_NS) < 0 ||
                pwm_write_if_changed(ch, "duty_cycle", 0) < 0 ||
                hw_pwm_enable(ch, 0) < 0) return -1;
        }
    }
    if (hw_pwm_stop() < 0) return -1;
    for (int ch = 0; ch < 2; ++ch) {
        struct pwm_state state;
        if (pwm_read_state(ch, &state) < 0) {
            fprintf(stderr, "Could not read PWM%d after setup.\n", ch);
            return -1;
        }
        if (state.period != PWM_PERIOD_NS || state.duty != 0 || state.enabled != 0) {
            fprintf(stderr, "PWM%d did not finish at 1 kHz, 0%% duty and disabled.\n", ch);
            return -1;
        }
    }
    printf("PWM3A and PWM3B ready: 1 kHz, 0%% duty, disabled.\n");
    return 0;
}

int robot_status(void)
{
    puts("=== BeagleBone AI / L298N / HC-SR04 diagnostics ===");
    puts("Configure the pad functions in the Device Tree before using the hardware.");

    struct gpio_map gpios;
    int status = hw_gpio_resolve(GPIO_GROUP_ALL, &gpios);
    puts("GPIO sysfs (read-only):");
    for (size_t i = 0; i < GPIO_SIGNAL_COUNT; ++i) {
        const struct gpio_pin *pin = &gpio_pins[i];
        printf("  %-9s %-7s %s:%-2u", pin->name, pin->pin,
               gpio_banks[pin->bank].name, pin->line);

        int number = gpios.numbers[i];
        if (number < 0) {
            puts("  sysfs number unresolved");
            continue;
        }
        printf("  sysfs GPIO%d", number);
        char path[128];
        unsigned long value;
        if (hw_gpio_path(number, "value", path, sizeof path) == 0 &&
            hw_read_ulong(path, &value) == 0)
            printf("  value=%lu\n", value);
        else
            puts("  unexported or unreadable");
    }
    if (find_pwm_chip() == 0) {
        printf("PWM: %s\n", pwm_chip);
        for (int ch = 0; ch < 2; ++ch) {
            if (find_pwm_channel(ch) != 0) {
                printf("  PWM%d: not exported\n", ch);
                continue;
            }
            struct pwm_state state;
            if (pwm_read_state(ch, &state) == 0)
                printf("  PWM%d: period=%lu ns duty=%lu ns enable=%lu\n",
                       ch, state.period, state.duty, state.enabled);
            else
                printf("  PWM%d: status unavailable\n", ch);
        }
    } else {
        fprintf(stderr, "Could not find eHRPWM3. Check the Device Tree.\n");
        status = -1;
    }
    puts("P9.17 and P9.18 each use two pads. Check for conflicts.");
    puts("Verify pin multiplexing, wiring, voltages, and motors separately.");
    return status == 0 ? 0 : -1;
}
