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

## Progress

- Mapping (Abdul): offline log-odds occupancy grid from lidar scans at known poses, exported as Jen's ObstacleMap (`parking_system/wp5_mapping/log_odds.py`, `config/mapping.json`).
- Mapping demo (Abdul): simulated drive past S2, map compared with `lot_map()`, then Jen's detector on both maps: `python3 scripts/detect_on_map.py`.
- Case worlds (Abdul): one world per test bay from Jen's generator, `python3 scripts/generate_case_worlds.py`, then `bash run_sim.sh world:=worlds/cases/s3/worlds/parking_lot.sdf case:=s3`.
- Low lidars (Abdul): /scan_low_front and /scan_low_rear mapped in a low layer, so the S3 aisle obstacle appears: `python3 scripts/detect_on_map.py s3 s2`.
- Live mapping (Abdul): `scripts/mapping_node.py` publishes the layered grid on /parking/grid (odom frame); `scripts/record_case.py s2` records a bag, `scripts/replay_bag.py s2` rebuilds it and runs Jen's detector.
- ROS scripts (Abdul): run `source /opt/ros/jazzy/setup.bash` first for `mapping_node.py`, `record_case.py` and `replay_bag.py`; check the live grid with `ros2 topic hz /parking/grid`.
- Localisation (Abdul): slam_toolbox (existing package) gives map -> odom with `config/slam_toolbox.yaml`; `mapping_node.py --ros-args -p frame:=map` maps in its frame; `replay_bag.py s2 --drift` shows odometry drift and its correction by scan matching.
- Drift sweep (Abdul): `replay_bag.py s1 s2 --sweep` prints pose error and wrong decisions over 5 seeds at 3 drift strengths; the gap is now measured over a strip, not single lines.
- S3 detector fix (Abdul, approved by Jen): `row_line()` ignores hits nearer than the minimum row distance (2.5 m), so S3 is found and rejected for no turning room.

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

## WP4 evaluation

Run `python3 scripts/run_reference_trials.py --trials 10 --first-seed 0` from the repo root.
This compares the final-footprint check and WP2 assessment on the same synthetic occupancy map and
seeded observation poses for S1–S6. Both methods share the detector, including its early rejections.
The map comes from the lot geometry. The expected labels are design references, pending independent
manoeuvre validation. Each seed varies the observation position, not the map or sensor noise.

`results/reference/trials.csv` records each decision and reason. `summary.csv` counts correct decisions,
unsafe acceptances, unnecessary rejections, pending decisions and missed bays. For conditional error
rates, divide unsafe acceptances by reference rejects and unnecessary rejections by reference accepts.
Report detection coverage alongside those rates. The comparison covers WP2 through assessment only.

For integrated parking runs, record one CSV per attempt from manoeuvre start through stop, using
`time_s,x_m,y_m,yaw_rad,clearance_m,contact`. Use simulation time, the ground-truth rear-axle pose in
the goal frame, obstacle clearance for the robot body and 0/1 contact. Score each trace with
`python3 scripts/score_parking_trace.py --help` for the goal and required tolerances. Fix tolerances
before running trials. The scorer outputs collision, minimum clearance, final position and heading
error, elapsed time and success. Live collection requires a synchronised trace from the simulator.
