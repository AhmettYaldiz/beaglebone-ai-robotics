#!/bin/sh
set -eu
cd "$(dirname "$0")/.."

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
root="$tmp/sys"
gpio="$root/class/gpio"
pwm="$root/class/pwm"
dt="$root/firmware/devicetree/base/ocp"
mkdir -p "$gpio" "$pwm" "$dt"

add_gpio_bank() {
    address=$1
    base=$2
    device="$root/devices/platform/$address.gpio"
    chip="$device/gpio/gpiochip$base"
    mkdir -p "$chip" "$dt/gpio@$address"
    ln -s "$device" "$chip/device"
    if [ ! -L "$device/of_node" ]; then
        ln -s "$dt/gpio@$address" "$device/of_node"
    fi
    ln -s "$chip" "$gpio/gpiochip$base"
    printf '%s\n' "$base" > "$chip/base"
    printf '32\n' > "$chip/ngpio"
}

# Build a read-only probe against the same resolver and status code as robot_demo.
cat > "$tmp/probe.c" <<'C'
#include "internal.h"
#include <stdio.h>
#include <string.h>

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    if (!strcmp(argv[1], "status")) return robot_status() < 0;

    unsigned groups;
    if (!strcmp(argv[1], "all")) groups = GPIO_GROUP_ALL;
    else if (!strcmp(argv[1], "sonar")) groups = GPIO_GROUP_SONAR;
    else if (!strcmp(argv[1], "encoders")) groups = GPIO_GROUP_ENCODERS;
    else return 2;

    struct gpio_map gpios;
    if (hw_gpio_resolve(groups, &gpios) < 0) return 1;
    for (size_t i = 0; i < GPIO_SIGNAL_COUNT; ++i)
        printf("%s%d", i == 0 ? "" : " ", gpios.numbers[i]);
    putchar('\n');
    return 0;
}
C
${CC:-cc} ${CPPFLAGS:--Iinclude -Isrc} ${CFLAGS:-} \
    "-DROBOT_SYSFS_ROOT=\"$root\"" src/hardware.c "$tmp/probe.c" \
    ${LDFLAGS:-} ${LDLIBS:-} -o "$tmp/probe"

add_gpio_bank 4805d000 160
add_gpio_bank 48051000 192
add_gpio_bank 48053000 224

chip="$root/devices/platform/48442200.pwm/pwm/pwmchip4"
mkdir -p "$chip/pwm-4:0" "$chip/pwm1" "$gpio/gpio165"
ln -s "$chip" "$pwm/pwmchip4"
printf '0\n' > "$gpio/gpio165/value"
for channel in "$chip"/pwm*; do
    printf '1000000\n' > "$channel/period"
    printf '0\n' > "$channel/duty_cycle"
    printf '0\n' > "$channel/enable"
done
[ "$("$tmp/probe" all)" = '165 166 178 164 234 209 177 208' ]
"$tmp/probe" status > "$tmp/status"
grep -Eq 'IN1 +P8\.07 +GPIO6:5 +sysfs GPIO165 +value=0' "$tmp/status"
grep -Eq 'LEFT ENC +P9\.18a +GPIO7:16 +sysfs GPIO208' "$tmp/status"
grep -q 'PWM0: period=1000000 ns duty=0 ns enable=0' "$tmp/status"
grep -q 'PWM1: period=1000000 ns duty=0 ns enable=0' "$tmp/status"

# Change kernel-assigned bases and verify the same physical pin mapping.
mv "$gpio/gpiochip160" "$tmp/original6"
mv "$gpio/gpiochip192" "$tmp/original7"
mv "$gpio/gpiochip224" "$tmp/original8"
add_gpio_bank 4805d000 320
add_gpio_bank 48051000 384
add_gpio_bank 48053000 448
rm "$root/devices/platform/48053000.gpio/of_node"
[ "$("$tmp/probe" all)" = '325 326 338 324 458 401 337 400' ]

# An unavailable bank only affects the modes that need it.
mv "$gpio/gpiochip448" "$tmp/unavailable8"
[ "$("$tmp/probe" encoders)" = '-1 -1 -1 -1 -1 -1 337 400' ]
if "$tmp/probe" status > "$tmp/status" 2>"$tmp/error"; then exit 1; fi
grep -q 'GPIO8 .*controller not found' "$tmp/error"
grep -Eq 'TRIG +P8\.36a +GPIO8:10 +sysfs number unresolved' "$tmp/status"
grep -Eq 'RIGHT ENC +P9\.25 +GPIO6:17 +sysfs GPIO337' "$tmp/status"
mv "$tmp/unavailable8" "$gpio/gpiochip448"

mv "$gpio/gpiochip320" "$tmp/unavailable6"
mkdir "$gpio/gpiochip320"
printf '320\n' > "$gpio/gpiochip320/base"
printf '32\n' > "$gpio/gpiochip320/ngpio"
[ "$("$tmp/probe" sonar)" = '-1 -1 -1 -1 458 401 -1 -1' ]
if "$tmp/probe" encoders 2>"$tmp/error"; then exit 1; fi
grep -q 'GPIO6 .*controller not found' "$tmp/error"

# Duplicate identities and offsets outside the bank fail explicitly.
ln -s "$gpio/gpiochip384" "$gpio/gpiochip385"
if "$tmp/probe" sonar 2>"$tmp/error"; then exit 1; fi
grep -q 'GPIO7 .*multiple matching controllers' "$tmp/error"
rm "$gpio/gpiochip385"
printf '17\n' > "$gpio/gpiochip384/ngpio"
if "$tmp/probe" sonar 2>"$tmp/error"; then exit 1; fi
grep -q 'ECHO .*line 17 is outside GPIO7' "$tmp/error"
[ -z "$(find "$root" -name export -o -name unexport)" ]

printf '%s\n' 'OK: GPIO mapping, per-mode validation, and read-only status'
