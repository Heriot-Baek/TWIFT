#!/usr/bin/env bash
set -euo pipefail

firmware=$(cd -- "$(dirname -- "$0")" && pwd)
project=$(dirname -- "$firmware")
avrdude="$project/.toolchain/data/packages/arduino/tools/avrdude/8.0.0-arduino1"
device_link=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_75834353430351409111-if00
mode=${1:-}
if [[ "$mode" != "--panel" && "$mode" != "--restore-panel" ]]; then
    echo 'Usage: firmware/servo_check.sh --panel | --restore-panel BACKUP' >&2
    exit 2
fi
if [[ ! -c "$device_link" ]]; then
    echo 'Could not find the Arduino Uno R3 on USB.' >&2
    exit 1
fi
mkdir -p "$firmware/build"
exec 9>"$firmware/build/pressure-plot.lock"
if ! flock -n 9; then
    echo 'Close the active force monitor and wait for the Uno firmware to be restored.' >&2
    exit 1
fi
device=$(realpath -e -- "$device_link")
image=baewooyeol/gello:latest
docker_options=(
    --pull=never --rm --network none --read-only
    --cap-drop ALL --security-opt no-new-privileges
    --user "$(id -u):$(id -g)" --group-add "$(stat -c '%g' "$device")"
    --device "$device:/dev/keystone-uno"
)

flash_before=flash-before.bin:r
application_before=application-before.bin:r
backup_mount=readonly
flash_mount=()

avr() {
    local backup_binding="type=bind,src=$backup,dst=/backup"
    if [[ "$backup_mount" == readonly ]]; then
        backup_binding+=,readonly
    fi
    docker run "${docker_options[@]}" \
        --mount "type=bind,src=$avrdude,dst=/avrdude,readonly" \
        --mount "$backup_binding" \
        "${flash_mount[@]}" \
        --entrypoint /avrdude/bin/avrdude "$image" \
        -C /avrdude/etc/avrdude.conf -p atmega328p -c arduino -P /dev/keystone-uno -b 115200 "$@"
}

restore() {
    local status=$?
    trap - EXIT
    flash_mount=()
    if avr -D -U "flash:w:/backup/$application_before" &&
       avr -n -U "flash:v:/backup/$flash_before"; then
        echo 'Original Uno firmware restored and verified.' >&2
        exit "$status"
    fi
    printf 'Could not restore the Uno firmware. Backup saved at %s\n' "$backup" >&2
    exit 3
}

if [[ "$mode" == "--restore-panel" ]]; then
    backup=$(realpath -e -- "${2:-}")
    if [[ "$backup" != "$firmware/backups/uno-servo-panel-"* ||
          ! -s "$backup/flash-before.bin" || ! -s "$backup/application-before.bin" ]]; then
        echo 'Could not find a valid Uno session backup to restore.' >&2
        exit 3
    fi
    restore
fi

"$firmware/build.sh" uno-servo >&2
umask 077
mkdir -p "$firmware/backups"
backup=$(mktemp -d "$firmware/backups/uno-servo-panel-XXXXXXXX")
printf 'Uno backup: %s\n' "$backup" >&2
backup_mount=rw
avr -n -U flash:r:/backup/capture.bin:r >&2
python3 - "$backup" <<'PY'
from pathlib import Path
import sys

backup = Path(sys.argv[1])
flash = (backup / "capture.bin").read_bytes()
if not 32256 <= len(flash) <= 32768 or all(byte == 255 for byte in flash[:32256]):
    raise SystemExit(f"Unexpected Uno flash read ({len(flash)} bytes).")
flash = flash.ljust(32768, b"\xff")
(backup / "flash-before.bin").write_bytes(flash)
(backup / "application-before.bin").write_bytes(flash[:32256])
PY
backup_mount=readonly
avr -n -U "flash:v:/backup/$flash_before" >&2
trap restore EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM
flash_mount=(--mount "type=bind,src=$firmware/build/uno_servo_check/uno_servo_check.ino.hex,dst=/bench.hex,readonly")
avr -D -U flash:w:/bench.hex:i >&2
flash_mount=()
docker run -i "${docker_options[@]}" \
    --mount "type=bind,src=$firmware/servo_check.py,dst=/opt/servo_check.py,readonly" \
    --entrypoint /usr/local/bin/python3 "$image" -u /opt/servo_check.py --port /dev/keystone-uno --panel
