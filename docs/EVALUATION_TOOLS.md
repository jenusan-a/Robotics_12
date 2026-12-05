# Evaluation tools

Three offline checks on finished run folders. They need no ROS or Gazebo, only Python 3 with NumPy;
the images also need Matplotlib (`sudo apt install python3-matplotlib`). Run them from `parking_lot_sim/`.
The code is in `parking_system/wp4_evaluation/`; the scripts in `scripts/` are entry points.

Each run folder holds `run.csv` (one row per sample: odometry, wheel angles, mission phase, guard state,
navigation and mission pose, and simulator ground truth when it was recorded), `decisions.jsonl` (one
event per line), `result.json` and the saved map `parking_map.pgm`/`.yaml`. Ground truth is read from the
`world_rear_x`, `world_rear_y` and `world_heading` columns of `run.csv`, or from `ground_truth.csv`
(`stamp_s`, `world_rear_x`, `world_rear_y`, `world_heading`) if the run folder contains one. It only
scores a run afterwards and never drives anything.

## Run replay

`python3 scripts/run_replay.py results/<run>`

Draws the run over its saved map and writes `replay.png` to the run folder (`--out` to change it). The
path is drawn in the frame the mission tracked (`mission_x`, `mission_y`, `mission_heading`, e.g. the SLAM
map frame) when `run.csv` has those columns and the frame is not odom, and from odometry otherwise. It is
coloured forward, reverse or stopped, and the final footprint is green if the car parked, red otherwise.

Numbered key moments: reversing stretches of 0.3 m or more, stops of 2 s or more with the guard state
that held the car, recoveries, interruptions, rejected bays, inspections, the parking manoeuvre and the
outcome. A side list gives their times and details and counts rejected survey goals by reason; a
timeline plots odometry speed. Ground truth, when present, is drawn dashed and aligned at the start.

Options: `--at T` adds a close-up at simulation time `T` (repeatable), `--gif FILE` an animation
(`--step` seconds per frame), `--json` prints the key moments as JSON.

## Localisation report

`python3 scripts/localisation_report.py results/<run 1> results/<run 2> --plot localisation.png --json localisation.json`

Checks the Markov grid search and particle filter against ground truth and prints a Markdown table,
one row per run:

| Column | Meaning |
| --- | --- |
| Seed offset | The deliberate start error, from `markov_localization_started` |
| Markov to PF | Time from the start of the grid search to seeding the particle filter |
| Markov estimate error | Error of the last grid-search estimate before the filter is seeded |
| Filter error at handover / at end | Error of the filter's own estimate, from the poses in `markov_*` and `particle_*` events |
| Relocalisations | `particle_relocalizing` events |
| Navigation pose RMSE | Error of the pose navigated on (`nav_map_*` while `navigation_source` is `particle_filter`) |
| Odometry error at end | Raw odometry error, for comparison |
| Mission pose RMSE / error at end | Error of the mission pose, shown when `run.csv` logs `mission_x/y/heading` |

The map frame is tied to the world by the first SLAM pose, so map-frame errors include any SLAM
distortion after start-up; odometry and odom-frame mission poses are tied at the first sample. `--plot`
draws estimate and odometry error over time; `--json` writes the full per-run reports. Without ground
truth only the event counts and timings are reported.

## Steering check

`python3 scripts/steering_check.py results/<run> --phases --json steering.json`

Checks from `run.csv` that the car stayed within its steering limit and turning radius, overall and,
with `--phases`, per mission phase.

| Column | How it is computed |
| --- | --- |
| Max steering | The two front-wheel angles (`steering_left`, `steering_right`) as one bicycle angle, cot(d) = (cot(d_left) + cot(d_right)) / 2 |
| Samples over limit | Bicycle angle above `steering_limit_rad` in `config/limo.json` (0.45 rad) |
| Min driven radius | `odom_v` / `odom_yaw_rate`, while moving at 0.2 m/s or more and turning at 0.02 rad/s or more |
| Turning samples below min radius | Driven radius below wheelbase / tan(0.45) = 1.865 / 0.483 = 3.86 m, less a tolerance (`--radius-tolerance`, default 0.05 m) |
| Mismatched wheel angles | Samples where the front wheels point in opposite directions, both by more than 0.01 rad, with the first time it happened. These are counted as straight for the steering limit and reported here instead |

The header line also gives the planning radius (`planning_radius_m` in `config/parking.json`, 4.75 m).
In the JSON an infinite radius (no turning samples) is written as `null`.
