# SLAM-Based Autonomous Parking for a Mobile Robot in Unmarked Environments

Implementation lives in `parking_lot_sim/parking_system/`. The scripts in
`parking_lot_sim/scripts/` call the package entry points.

**Demo:** [one full run from the entrance](docs/demo.mp4): the robot surveys the car park with no map, rejects S6 while a pedestrian crosses its mouth, then reverse-parks in S1 (1:53, survey at 8×, parking at 2×).

## Requirements

`run_autonomous.sh` requires Ubuntu 24.04 with ROS 2 Jazzy at `/opt/ros/jazzy`. Before launching it runs
`scripts/check_runtime.py`, which reports anything missing. The packages it checks for install with:

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-rviz2 ros-jazzy-robot-state-publisher python3-numpy
```

All commands below are run from `parking_lot_sim/`.

## Running

Start Gazebo, SLAM and the parking mission from the entrance (scenario `overview`):

```bash
bash run_autonomous.sh
```

Start at a test case instead. The options are `overview`, `S1`–`S6`, `GW-2`, `GW-1`, `GW+1`, `GW+2`, `GE-1` and `GE+1`:

```bash
bash run_autonomous.sh scenario:=S3
```

Run headless:

```bash
bash run_autonomous.sh gui:=false rviz:=false
```

Open the scene only, without the mission. Add a case name, such as `GW+1`, to open that case:

```bash
bash run.sh
```

| Launch argument | Default | Meaning |
| --- | --- | --- |
| `scenario` | `overview` | Start pose and world: `overview` explores from the entrance; the others start at a test case |
| `gui`, `rviz` | `true` | Gazebo client and RViz |
| `pedestrians` | `true` | `false` removes the scripted pedestrians from the world |
| `autostart` | `true` | `false` starts Gazebo, mapping and the planner without the parking mission |
| `output_root` | `results/` | Where the run folder is written |
| `record_ground_truth` | `true` | Write `ground_truth.csv` beside `run.csv` (used only for evaluation) |
| `localization_offset_x`, `_y`, `_yaw` | `0.0` | Test offset applied to the localisation seed (m, m, rad) |

Stop a run with Ctrl+C. The test cases are described in `config/parking_scenarios.json` and
[`docs/BOUNDARY_CASES.md`](docs/BOUNDARY_CASES.md).

## Testing

These run the unit tests (including the work-package independence test), the world, robot and sensor checks,
and the scenario and boundary-case checks:

```bash
source /opt/ros/jazzy/setup.bash
python3 -m unittest discover -s tests
python3 scripts/validate_world.py
python3 scripts/validate_scenarios.py
```

## Evaluating runs and reproducing results

Replace `<run>` with a run folder under `results/` and `<case>` with a scenario name. `steering_check.py` and
`localisation_report.py` accept several run folders.

| Purpose | Command |
| --- | --- |
| Score one run against simulator ground truth | `python3 scripts/evaluate_run.py results/<run> --scenario <case>` |
| Run several cases headless and score each against its expected outcome ([`docs/BATCH_RUNS.md`](docs/BATCH_RUNS.md)) | `python3 scripts/run_batch.py --scenarios S1 S2 S3 S4 S5 S6 overview --repeat 3 --timeout 1200` |
| Gap-width boundary cases ([`docs/BOUNDARY_RESULTS.md`](docs/BOUNDARY_RESULTS.md)) | `python3 scripts/run_batch.py --scenarios GW-2 GW-1 GW+1 GW+2 GE-1 GE+1` |
| Independent FEASIBLE / INFEASIBLE labels for every case | `python3 -B scripts/reference_labels.py --format markdown` |
| Paired offline decisions, final pose only against final pose plus swept path (results in `offline_results/`) | `python3 -B scripts/offline_decisions.py --out results/offline_decisions` |
| Static routes to staging and into the bay for the boundary variants | `python3 -B scripts/staging_reachability.py` |
| First accepted opening width per check | `python3 -B scripts/entry_limit_sweep.py --start 2.00 --stop 3.60 --step 0.02 --shifts 12` |
| Steering limit and turning radius in recorded runs | `python3 scripts/steering_check.py results/<run> --phases` |
| Localisation error against ground truth | `python3 scripts/localisation_report.py results/<run> --plot loc.png` |
| Replay a run offline (writes `<run>/replay.png`) | `python3 scripts/run_replay.py results/<run>` |

`--timeout` for `run_batch.py` is in wall-clock seconds; set it above `mission_timeout_s` in
`config/parking.json` divided by the simulator's real-time factor so the mission ends each run itself.

## Architecture

How the work packages, ROS nodes and data flow fit together is described in
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).
