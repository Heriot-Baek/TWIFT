#!/usr/bin/env bash
# Run from any directory after building gello-jenga:local with ./run.sh build.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

# Keep the container away from trial data. Unpack only the expected outputs
# as the caller, even if the image runs as root or Docker remaps user IDs.
stage=$(mktemp -d "$PWD/experiments/.pilot-XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
artifacts=(
    benchmarks/cup_pilot_{traces,summary}.csv
    figures/{cups,jenga}_{overview,wrist}.png
)
docker run --rm --network none --pull=never \
    --env MUJOCO_GL=egl --env LIBGL_ALWAYS_SOFTWARE=1 \
    --mount "type=bind,src=$PWD/experiments/cup_pilot.py,dst=/opt/gello-jenga/experiments/cup_pilot.py,readonly" \
    --mount "type=bind,src=$PWD/experiments/render_scene.py,dst=/opt/gello-jenga/experiments/render_scene.py,readonly" \
    --entrypoint /bin/sh gello-jenga:local -ec '
        python=/root/gello_software/.venv/bin/python
        "$python" -B experiments/cup_pilot.py >&2
        "$python" -B experiments/render_scene.py --task both >&2
        tar -C experiments -cf - "$@"
    ' reproduce "${artifacts[@]}" |
    tar -C "$stage" --no-same-owner -xf - "${artifacts[@]}"

mkdir -p experiments/{benchmarks,figures}
for artifact in "${artifacts[@]}"; do
    mv -fT -- "$stage/$artifact" "experiments/$artifact"
done
python3 -B experiments/plot_pilot.py
