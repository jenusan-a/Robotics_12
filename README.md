# LIMO Autonomous Parking

An Ackermann-steered LIMO explores an unmarked car park in Gazebo. The default mission builds a map from lidar and odometry with SLAM Toolbox. The vehicle selects observation goals from the online map, uses Nav2 to reach them, and parks when a measured opening and reverse path meet the clearance requirements. Discrete Markov localisation initialises a particle filter during the survey. The motion guard checks live lidar and odometry independently of the planner.

An observer measures candidate openings from the online planning map. RViz displays shaded red outlines for measured rejections for ten seconds, alongside the map, three lidar streams, vehicle and particle estimates. The evaluator associates the recorded measurements with the numbered experiment regions after a run.

| Test scenario | Evidence |
| --- | --- |
| 1 | Clearance of sampled perpendicular footprints between misparked cars |
| 2 | Clearance of sampled final footprints and straight reverse probes at a restricted entrance |
| 3 | Recurring motion across the bay entrance |
| 4 | Clearance of sampled perpendicular footprints between inward-angled cars |
| 5 | Perpendicular reverse entry, final position, heading and standstill |

## Run the simulation

Use Ubuntu 24.04, either native or under WSL 2, with ROS 2 Jazzy and Gazebo Harmonic. With the Jazzy package repository configured, install the dependencies.

```bash
sudo apt update
sudo apt install ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-rviz2 \
  ros-jazzy-robot-state-publisher python3-numpy
```

Open an Ubuntu terminal in the extracted `LIMO_Autonomous_Parking` directory.

```bash
cd parking_lot_sim
bash run_autonomous.sh
```

Use `bash run_autonomous.sh gui:=false rviz:=false` for a headless run. The historical workflows are available with `course_mode:=single_pass` and `course_mode:=two_lap`. The launcher prints the output directory. Press **Ctrl+C** to exit after the vehicle reports `parked`.

## Headless batch runs

From `parking_lot_sim`, run the default demo and S1 sequentially with a 15-minute wall-clock limit each:

```bash
python3 scripts/run_batch.py --scenarios overview S1 --timeout 900
```

Use `overview` or `S1`–`S6` in any order, including repeats. Each invocation creates a new
directory under `results/batch` (override with `--output`). Each attempt saves its command,
combined launch log, outcome and any mission recordings. The batch summary keeps timeouts
and launch failures alongside completed runs. The runner continues after a failed case,
stops the active launch on Ctrl+C and exits nonzero if any case did not park.

Add `--repeat 3` to run three rounds in the requested order (overview, S1, overview, S1, overview, S1).
To export batch summaries to a single CSV with one row per attempt, run from `parking_lot_sim`:

```bash
python3 scripts/export_batch_csv.py results/batch/batch-*/summary.json > trials.csv
```

Each attempt records the Git commit and whether tracked files had staged or unstaged changes at batch startup. Older summaries and source archives without Git metadata export with blank version fields.

`outcome_wall_s` measures wall-clock time from launch to the observed result, failure or timeout. `elapsed_wall_s` also includes launcher shutdown. Older summaries export a blank `outcome_wall_s` field.

Add `--evaluate` to save independent Gazebo metrics in each attempt's `evaluation.json`, including recorded clearance, contact events and final pose error when available. Check `evaluation.log` for evaluator errors or missing recordings. Evaluation runs after each attempt's outcome is saved, outside the mission timeout and timings.

## Verify a run

Run the scene and unit checks from `parking_lot_sim`.

```bash
python3 -B scripts/validate_scenarios.py
PYTHONPATH=./scripts python3 -B -m unittest discover -s tests
```

Replace `<run-directory>` with the output path printed by the launcher. The independent evaluator checks Gazebo poses, contact events and scene geometry. Its opening evidence includes the measured width, sampled footprints and reverse-probe result where available.

```bash
python3 -B scripts/evaluate_run.py "<run-directory>" --check-demonstration
```

## Adaptive parking clearance

In the default `explore` mode, the car checks the two sides and rear of each
candidate bay after stopping for fresh scans. Weak map coverage or low particle
tracking quality increases `parking_clearance_m` above its 0.10 m base by up to
`adaptive_parking_max_extra_m` (0.06 m by default). The selected margin stays
fixed for that parking attempt and is reused for path checks and final verification.
The normal unknown-space, collision and live obstacle checks still apply.

Coverage is the lowest fraction of classified cells along any sampled side or
rear boundary. Pose quality uses the existing particle cluster mass and scan
match scores. These are indicators, not calibrated error probabilities. Each
`adaptive_parking_clearance` entry in `decisions.jsonl` records the inputs and
selected margin. Set `adaptive_parking_max_extra_m` to `0.0` for a fixed-margin
control run. The standalone scenario modes and existing offline comparison keep
their fixed margins.

## Independent evaluation poses

The autonomous launch starts a separate `ground_truth_recorder` process and places
`ground_truth.csv` next to `run.csv`. The mission node does not subscribe to
`/parking/evaluation_pose`. Legacy world-pose columns remain empty in new
`run.csv` files so existing non-pose readers keep their column layout.

The evaluator automatically uses the sidecar when present and still supports
older runs with embedded world poses. It uses source timestamps, without
interpolation or future poses; missing, stale or wrong-frame data is reported.
See [the recording instructions](docs/GROUND_TRUTH_RECORDING.txt) for standalone
recording, migration/parity checks and the alignment rules.

Model attribution and licensing are in [LIMO model resources](parking_lot_sim/models/limo/README.md).

## Development history

The source in this repository comes from the [v0.7.4 delivery](https://github.com/Rohan-Harvey/IR_Group12/commit/b94985bb84a04a9bf0adaed26801135a1fdb9e59). Earlier work in this repository is preserved on the [pre-import branch](https://github.com/jenusan-a/Robotics_12/tree/archive/pre-v074-import). See [contributions](docs/CONTRIBUTIONS.md) for the earlier records.
