#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
./robot_demo --help | grep -q -- '--motor-demo --wheels-raised'
./robot_demo | grep -q -- '--status'
if ./robot_demo --motor-demo >/dev/null 2>&1; then
    echo "ERROR: the motor test accepted an invocation without --wheels-raised" >&2
    exit 1
fi
echo "OK: CLI and motor test options"
