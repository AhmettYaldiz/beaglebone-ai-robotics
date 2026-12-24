#!/bin/sh
set -eu
cd "$(dirname "$0")/.."

if output=$(./robot_demo --motor-demo --wheels-raised </dev/null 2>&1); then
    echo "ERROR: the motor test requires an interactive terminal" >&2
    exit 1
fi

if [ "$output" != "An interactive terminal (TTY) is required." ]; then
    printf '%s\n' "$output" >&2
    exit 1
fi

echo "OK: the motor test rejects noninteractive input before hardware initialization"
