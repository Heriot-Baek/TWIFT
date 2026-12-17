#!/usr/bin/env bash
set -euo pipefail
project=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
toolchain="$project/.toolchain"
if [[ ${1:-uno-servo} != uno-servo ]]; then
    echo 'Usage: firmware/build.sh [uno-servo]' >&2
    exit 2
fi
export ARDUINO_DIRECTORIES_DATA="$toolchain/data"
export ARDUINO_DIRECTORIES_DOWNLOADS="$toolchain/downloads"
export ARDUINO_DIRECTORIES_USER="$toolchain/user"
export ARDUINO_BUILD_CACHE_PATH="$toolchain/cache"
exec "$toolchain/bin/arduino-cli" compile \
    --fqbn arduino:avr:uno \
    --build-path "$project/firmware/build/work-uno_servo_check" \
    --output-dir "$project/firmware/build/uno_servo_check" \
    "$project/firmware/uno_servo_check"
