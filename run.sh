#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$root"
image=gello-jenga:local
if [[ ${1:-} == build ]]; then
    exec docker build --network none --tag "$image" .
fi

demo=false
headless=false
force_stream=false
for arg in "$@"; do
    case "$arg" in
        --help|-h) exec docker run --pull=never --rm --network none "$image" --help ;;
        --demo) demo=true ;;
        --headless) headless=true ;;
        --force-stream) force_stream=true ;;
    esac
done

docker_args=(--pull=never --rm --network none --name gello-jenga)
control_dir=${TWIFT_MUJOCO_CONTROL_DIR:-}
task=${TWIFT_MUJOCO_TASK:-cups}
# A panel that was already running during a rename still exports its old
# prefix on Reconnect. Only use its own temporary mode directory.
if [[ $force_stream == true && -z $control_dir ]]; then
    while IFS= read -r key; do
        [[ $key =~ ^([A-Z][A-Z0-9_]*)_MUJOCO_CONTROL_DIR$ ]] || continue
        prefix=${BASH_REMATCH[1]}
        candidate=${!key}
        [[ $candidate == /* && ${candidate##*/} == "${prefix,,}-mujoco-"* ]] || continue
        if [[ -n $control_dir ]]; then
            echo 'Multiple MuJoCo control directories found. Restart the panel.' >&2
            exit 1
        fi
        control_dir=$candidate
        task_key=${prefix}_MUJOCO_TASK
        task=${!task_key:-$task}
    done < <(compgen -e)
fi
if [[ -n "$control_dir" ]]; then
    if [[ ! -O $control_dir || ! -f $control_dir/mode || ! -r $control_dir/mode ]]; then
        echo 'MuJoCo control file is missing or unreadable. Restart the panel.' >&2
        exit 1
    fi
    docker_args+=(--mount "type=bind,source=$control_dir,target=/run/twift,readonly")
    set -- "$@" --mode-file /run/twift/mode
fi
if [[ "$demo" == false ]]; then
    port=/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_D5C0B6CC50304A46462E3120FF0D1335-if00
    if [[ -c "$port" ]]; then
        device=$(readlink -f -- "$port")
        docker_args+=(--device "$device:/dev/gello-leader:rw")
    elif [[ -z "$control_dir" ]]; then
        echo 'Connect the GELLO OpenRB-150 via USB and try again.' >&2
        exit 1
    fi
    calibration="$root/config/leader.json"
    if [[ -f "$calibration" ]]; then
        docker_args+=(--mount "type=bind,source=$calibration,target=/root/GELLO_logs/.calibration/leader.json,readonly")
    fi
fi

if [[ "$headless" == false ]]; then
    if [[ ! ${DISPLAY:-} =~ ^(unix)?:[0-9]+(\.[0-9]+)?$ ]] || ! command -v xauth >/dev/null; then
        echo 'To open the MuJoCo window, run this command in a local Linux X11 session with xauth installed.' >&2
        exit 1
    fi
    display_auth=$(mktemp -d)
    trap 'rm -f -- "$display_auth/Xauthority"; rmdir -- "$display_auth"' EXIT
    xauth extract "$display_auth/Xauthority" "$DISPLAY"
    if [[ ! -s "$display_auth/Xauthority" ]]; then
        echo 'Could not read X11 credentials for this display. Run the command from a desktop terminal.' >&2
        exit 1
    fi
    docker_args+=(--hostname "$(hostname)" --env DISPLAY --env XAUTHORITY=/tmp/gello-xauthority
                  --env LIBGL_ALWAYS_SOFTWARE=1
                  --mount type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix,readonly
                  --mount "type=bind,source=$display_auth/Xauthority,target=/tmp/gello-xauthority,readonly")
fi

if [[ "$force_stream" == false ]]; then
    docker run "${docker_args[@]}" "$image" "$@"
    exit
fi

# The panel owns this process and uses SIGTERM to close the simulator.
docker run "${docker_args[@]}" "$image" --task "$task" "$@" &
docker_pid=$!
trap 'kill -TERM "$docker_pid" 2>/dev/null || true' INT TERM
status=0
wait "$docker_pid" || status=$?
if kill -0 "$docker_pid" 2>/dev/null; then
    wait "$docker_pid" || status=$?
fi
exit "$status"
