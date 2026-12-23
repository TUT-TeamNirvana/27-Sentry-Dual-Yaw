#!/usr/bin/env bash
# Run from sp_vision_25, with the main vision service stopped and the Daheng camera idle.
set -euo pipefail
src=$(cd "$(dirname "$0")" && pwd)
d=$(mktemp -d)
echo "Results in $d"
cp "$src"/{base,block,urb,buffer,repeat}.yaml "$src/analyze.py" "$d/"
for case_name in base block urb buffer repeat; do
  sudo -n systemd-run --quiet --wait --pipe --collect --uid="$(id -un)" --gid="$(id -gn)" \
    -p LimitRTPRIO=99 -p LimitCORE=0 --working-directory="$PWD" \
    /usr/bin/timeout --preserve-status -k 5 40 /usr/bin/taskset -c 4-7 \
    "$PWD/build/rk3588-unified/camera_test" -c="$d/$case_name.yaml" >"$d/$case_name.log" 2>&1
  python3 "$d/analyze.py" "$case_name"
done
