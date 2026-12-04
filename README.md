# Parking robot and scenes (WP1)

ROS 2 Jazzy · Gazebo Harmonic · AgileX LIMO (Ackermann steering, 360° lidar, two near-ground lidars, odometry, contact sensor)

**WP1 progress:** Added the LIMO sensor and steering setup, six parking test bays and simulation checks.

## Setup

From the root of this checkout in a ROS 2 Jazzy environment with Gazebo Harmonic, run:

```bash
source /opt/ros/jazzy/setup.bash
```

## Run

Open the simulation:
`bash run_sim.sh`

Open with RViz:
`bash run_sim.sh rviz:=true`

Run headless:
`bash run_sim.sh gui:=false`

To start beside a specific bay, use its command in **Test bays** below.

Start the robot elsewhere (x, y, yaw in degrees):
`bash run_sim.sh start:=-20,-6.65,0`

Drive a test curve (with the simulation open):
`python3 scripts/check_sim.py`

Rebuild the world after editing `config/lot_design.json`:
`python3 scripts/generate_parking_lot.py`

## Check

Offline tests:
`python3 -m pytest tests -q`

Full simulation check:
`bash scripts/smoke_test.sh`

Full simulation check from a test bay:
`bash scripts/smoke_test.sh case:=s3`

Black Gazebo window:
`export LIBGL_ALWAYS_SOFTWARE=1`

## Test bays

Each command starts the robot beside the selected bay in the same parking lot. The expected decision is the scenario design target. Stop the current simulation with Ctrl+C before starting another.

| Bay | Test | Expected | Run from the repository root |
| --- | --- | --- | --- |
| S1 | 2.6 m gap | REJECT | `bash run_sim.sh case:=s1` |
| S2 | 2.8 m gap | ACCEPT | `bash run_sim.sh case:=s2` |
| S3 | Aisle obstacle leaves 3.0 m in front of the bay | REJECT | `bash run_sim.sh case:=s3` |
| S4 | Neighbour protrudes 1.5 m | ACCEPT | `bash run_sim.sh case:=s4` |
| S5 | Neighbours angled 20° inward | REJECT | `bash run_sim.sh case:=s5` |
| S6 | Neighbours staggered +0.7 m / −0.4 m | ACCEPT | `bash run_sim.sh case:=s6` |

## Fully occupied lot

Run `bash run_sim.sh world:=worlds/fully_occupied.sdf` to start at the entrance of a full lot with a clear driving aisle. The expected outcome after a complete search is zero accepted bays and zero parking attempts.
Rebuild this variant with `python3 scripts/generate_parking_lot.py --fully-occupied`. Its reference geometry is in `config/fully_occupied_ground_truth.json`.
