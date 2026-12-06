# SLAM-Based Autonomous Parking for a Mobile Robot in Unmarked Environments

The default run starts at the car park entrance and explores online before attempting a reverse park. Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. The launcher checks the runtime dependencies.

```bash
cd parking_lot_sim
bash run_autonomous.sh
```

For a headless run, use `bash run_autonomous.sh gui:=false rviz:=false`. Add `scenario:=S1` to run a standalone scenario. To validate the scenes and run the unit tests from `parking_lot_sim`:

```bash
source /opt/ros/jazzy/setup.bash
python3 -B scripts/validate_scenarios.py
PYTHONPATH="./scripts:${PYTHONPATH:-}" python3 -B -m unittest discover -s tests
```

See the [architecture](docs/ARCHITECTURE.md), [batch and evaluation instructions](docs/BATCH_RUNS.md), and [near-boundary results](docs/BOUNDARY_RESULTS.md).

## Contributions and development records

See [contributions and development history](docs/CONTRIBUTIONS.md). This release uses the runtime from the [integrated development branch](https://github.com/jenusan-a/Robotics_12/tree/ece1a4d57259d6f74dd3a72fe827f0dd69832431), with [replay, localisation and steering checks](https://github.com/jenusan-a/Robotics_12/pull/18), [scenario batch runs](https://github.com/jenusan-a/Robotics_12/pull/19), [offline evaluation](https://github.com/jenusan-a/Robotics_12/pull/20), [independent ground-truth recording](https://github.com/jenusan-a/Robotics_12/pull/21), and [adaptive parking clearance](https://github.com/jenusan-a/Robotics_12/pull/22).

The [previous main snapshot](https://github.com/jenusan-a/Robotics_12/tree/a514ab4601cf0b0b8cf19f38f947e899bc3aa6fe) contains the earlier implementation and its run instructions. The retained [live results](parking_lot_sim/live_results/live_runs.csv), [offline results](parking_lot_sim/offline_results/summary.md), [replay](docs/RUN_REPLAY.md), [localisation](docs/LOCALISATION_CHECK.md), [steering](docs/STEERING_CHECK.md), and [recorder](parking_lot_sim/evidence/ground_truth_recorder/Validation.json) records describe earlier versions. Use the current instructions above when reproducing the integrated release.

Model attribution is in the [bundled LIMO documentation](parking_lot_sim/models/limo/README.txt).
