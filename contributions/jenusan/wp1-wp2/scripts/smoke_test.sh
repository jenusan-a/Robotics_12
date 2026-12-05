#!/usr/bin/env bash
# Launch the simulation headless, run scripts/check_sim.py against it, then shut it down.
set -o pipefail
[[ -n ${ROS_DISTRO:-} ]] || source /opt/ros/jazzy/setup.bash
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
export ROS_DOMAIN_ID=$((100 + $$ % 100)) GZ_PARTITION=smoke_test_$$ ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
log=$(mktemp -t parking_sim_XXXX.log)
setsid ros2 launch launch/simulation.launch.py gui:=false "$@" >"$log" 2>&1 &
group=$!
trap 'kill -INT -- -$group 2>/dev/null; sleep 3; kill -KILL -- -$group 2>/dev/null' EXIT
sleep 15
python3 scripts/check_sim.py
status=$?
[[ $status -eq 0 ]] || echo "Simulation log: $log"
exit $status
