#!/bin/sh
set -eu
ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
mkdir -p "$ROOT/build/aarch64"
"$ROOT/scripts/gcc-arm-10.2" g++ \
    -std=c++11 -Wall -Wextra -O3 -g -pthread \
    -Wno-deprecated-copy -fno-strict-aliasing -Wno-unused-parameter \
    MotorTestDirect.cpp -o build/aarch64/TEST_COMMUNICATION "$@"
"$ROOT/scripts/gcc-arm-10.2" readelf -h build/aarch64/TEST_COMMUNICATION
