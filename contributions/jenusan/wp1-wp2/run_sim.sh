#!/usr/bin/env bash
set -eo pipefail
[[ -n ${ROS_DISTRO:-} ]] || source /opt/ros/jazzy/setup.bash
cd "$(dirname -- "${BASH_SOURCE[0]}")"
exec ros2 launch launch/simulation.launch.py "$@"
