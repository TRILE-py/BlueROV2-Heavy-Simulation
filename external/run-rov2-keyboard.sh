#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export PYTHONPATH="$root/.sitl-python${PYTHONPATH:+:$PYTHONPATH}"
export MAVLINK20=1
for argument in "$@"; do
    if [[ "$argument" == --current || "$argument" == --turbidity || "$argument" == --ping-warning* ]]; then
        if [[ ${ROS_DISTRO:-} != humble ]]; then
            set +u
            source /opt/ros/humble/setup.bash
            set -u
        fi
        break
    fi
done
exec python3 "$root/rov2_keyboard.py" "$@"
