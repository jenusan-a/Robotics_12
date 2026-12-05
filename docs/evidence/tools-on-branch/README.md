# Teammate tools on the Phase 2 branch: status and results

Recorded on 5 December 2026. This covers the evaluation and testing work from every open teammate PR. For each tool it says whether it works on `jenusan/s1-start` (the Phase 2 modular code with the SLAM-frame mission), and what Rohan's tools measured on the 28 runs of the main-vs-branch comparison ([../main-vs-branch/README.md](../main-vs-branch/README.md)).

## Summary

- **Status:** every tool either works on the branch or has been ported to it. Combined on one copy, all **151 unit tests pass**. Three tools have never run live on the branch: Yikun's recorder, Abdullah's batch runner and the boundary generator.
- **Steering:** over 14 runs, the branch never steered past the 0.45 rad limit or turned tighter than the 3.86 m minimum radius. `main` broke both limits in 2 of its 14 runs.
- **Localisation:** the pose the branch's car tracks stayed within 0.01–0.02 m of ground truth in S1 and 0.09–0.16 m in exploration, while odometry on the same runs drifted 0.10–1.78 m.
- **Leaving the lot:** two `main` runs drove out of the car park through the entrance, ending 117 m and about 295 m away. No branch run left the lot.

## Tool status

Each teammate's work was trial-merged onto its own branch, built from `jenusan/s1-start`. Each of those branches has a note in `docs/integration/`.

| Tool | Owner, PR | Branch | Changes needed | Works on branch? | Evidence |
|---|---|---|---|---|---|
| Run replay (`run_replay.py`) | Rohan, #11 | `jenusan/try-rohan-prs` | Draws map-frame runs in the map frame | Yes | Old runs give byte-identical output; on map-frame runs the path lines up with the saved map |
| Localisation check (`localisation_report.py`) | Rohan, #12 | `jenusan/try-rohan-prs` | Adds the tracked (mission) pose error | Yes | Ran on all comparison runs (below) |
| Steering check (`steering_check.py`) | Rohan, #13 | `jenusan/try-rohan-steering` | None | Yes | Ran on all 28 comparison runs (below) |
| Offline decision comparison, reference labels, reachability audit | Hirsi, #10 | `jenusan/try-hirsi-trials` | Loads its four building blocks from `parking_system` | Yes | Reproduces his committed results exactly: 2,684 decisions; zero noise: final-only 2/6 unsafe, full check 0/6 unsafe and 3/5 rejected |
| Ground-truth recorder (`record_ground_truth.py`) | Yikun, #8 | `jenusan/try-yikun-recorder` | Ported across 7 files | Offline only | Evaluator parity exact on his recorded runs. **Needs one live run** |
| Decision and motion metrics | Abdullah, #5/#7 (record) | `jenusan/try-abdullah-trials` | Test path only | Yes, as a record | 2 tests pass, 1 skipped (old layout); reproduces his summary. His old trial runner and scenario labels don't match the current scenes |
| Batch runner (`run_batch.py`) | Abdullah, #9 | not yet on a branch | One-line test import fix | Offline only | 3 tests pass. **Never run live**; scenario list lacks the GW/GE cases; counts every non-park as failure |
| Scenes, fully occupied lot, live baseline | Abdullah, #14 (+ #6) | not yet on a branch | — | Record | Merges with one doc conflict. Baseline: `main` overview parked 3/3, S1 timed out 3/3 |
| WP6 state machine (earlier design) | Yikun, #4 | record inside `jenusan/try-yikun-recorder` | — | Record | Superseded by `wp6_control` |
| Boundary generator (`generate_boundary_cases.py`) | Jenusan | `jenusan/boundary-generator` (on `main`) | Port to the Phase 2 branch | Not yet on this branch | 118 tests pass on its own branch. **Never run in Gazebo** |

**Dry run with everything combined:** all five trial branches plus PRs #9 and #14 were merged onto one throwaway copy of `jenusan/s1-start`. The five branches merged without conflicts. PR #9 conflicted only in `README.md`, and PR #14 only in `docs/CONTRIBUTIONS.md`. With the batch-runner test's import path fixed, all 151 tests pass.

## Independent review of the transfers

Each trial branch was reviewed by a separate read-only reviewer. The reviewer compared the teammate's original code with the transferred code and treated the integration notes as claims to test.

### Rohan, steering check (`jenusan/try-rohan-steering`): correct

- **Files:** byte-identical to his branch and to PR #13 (same head, 8997b1e). The merge changed nothing else.
- **Inputs:** every column and setting the tool reads means the same thing on the branch as on old `main`:
  - `odom_v` and `odom_yaw_rate` are the raw `/odom` twist, which the map-frame change never transforms.
  - The steering columns are the wheel joint angles.
  - The limits are unchanged: 0.45 rad, wheelbase 1.865 m, planning radius 4.75 m.
- **The 3.86 m minimum** (wheelbase ÷ tan 0.45) is correct. It is a rear-axle radius, which is what odometry reports. Converting the two wheel angles back to one steering angle matches how Gazebo steers the wheels.
- **The quoted results reproduce exactly.**
- **Blind spots** (not bugs that change a verdict):
  - When the two front wheels point in opposite directions, the tool scores that sample as straight. For example, in branch S4 run 1 at 61–64 s the left wheel is pinned at its joint stop. A jammed or mismatched wheel therefore goes unnoticed.
  - The 0.05 m tolerance is hard-coded, and it is what hides the 3.84 m and 3.85 m samples.
  - The `--json` output writes `Infinity`, which strict JSON parsers reject.
- **Corrections to its integration note:**
  - The two map-frame runs it cites live only in the session scratchpad. The 14 branch runs here give the same verdict and are the durable evidence.
  - `main` S6 run 3's violations (0.494 rad, 3.45 m) happen around 472 s, while the IMU shows a spin of 1.55 rad/s that wheel odometry doesn't register: probably a collision or a skid.

### Abdullah, S3 trial record (`jenusan/try-abdullah-trials`): correct, but incomplete

- **Files:** six of the seven record files are byte-identical to PR #9. The seventh, `test_wp4_metrics.py`, differs only by the import-path commit b1925e5, which changes no assertion or metric code. `metrics.py` and `score_parking_trace.py` match PRs #5 and #7.
- **Results:**
  - `decision_summary` reproduces `summary.csv` exactly.
  - Re-running his PR #7 trial runner at commit 66d1302 gives byte-identical `trials.csv` and `summary.csv`.
  - Those two CSVs were generated by Yu Chang, not committed by Abdullah, but they are what Abdullah's code produces.
- **Confirmed limits:**
  - The old runner can't run on the branch (`ModuleNotFoundError: synthetic_lot`).
  - His S1–S6 labels differ from the current scenes.
- **Missing from the branch:**

  | Item | Source | Importance |
  |---|---|---|
  | `run_batch.py` and its test | PR #9 | **High**: the only multi-run tool |
  | Live baseline: `main` overview 3/3 parked, S1 3/3 timeout | PR #14 | Medium: matches our comparison |
  | B1–B5 and E1–E6 scenes, tier 1/2 experiment design | PR #14 | Medium: his own design and generator; can't be launched with `scenario:=` |
  | Fully occupied lot | PRs #6, #14 | Low–medium: would need regenerating for the current lot |

- **`run_batch.py` on the branch** works with the branch launcher unchanged, but it has these problems:
  1. Its test needs `scripts/` on the import path.
  2. It never compares a run with the expected label. Correct rejections in S2–S5 end as `failed` or a timeout and count as batch failures.
  3. The mission's own time limit and the batch's wall-clock limit share the status `timeout`.
  4. If the runner is killed, or the terminal is closed, Gazebo and ROS keep running orphaned. Only Ctrl+C is handled.
  5. A second Ctrl+C during cleanup aborts it, and no outcome is written.
- **Corrections to its integration note:**
  - It should say that Yu Chang generated the CSVs.
  - Its question about what a batch runner should do overlooks PR #9, which already contains one. The note also doesn't mention PRs #14 or #6.

### Hirsi, offline decision harness (`jenusan/try-hirsi-trials`): correct

- **Merge:** the merge brings in exactly his 28 files, identical to `abdul/paired-trials`. Every other file is unchanged.
- **Adaptation:** it only changes where the harness loads its code from. His decision rules, labels, noise model and scoring are untouched.
- **Equivalence:** the four modular building blocks (`Point`, `Footprint`, `OccupancySnapshot`, `reverse_entries`) are identical to the v0.7.4 originals, including the swept-path audit they call. This was checked by comparing code structure and the live objects at runtime. The config values they read are unchanged.
- **Reproduction:**
  - `--trials 30 --seed 12074` reproduces `results.csv` (2,684 rows) and `reference_labels.json` byte for byte, both on the branch and from the v0.7.4 ZIP.
  - The staging audit and the reference-case table also reproduce.
  - `tradeoff.png` differs by rendering only: a pixel difference of 1 out of 255.
- **The S1 start change** affects no harness result.
- **Scope, important for the report:**
  - The harness tests the v0.7.4 final-pose check and reverse-entry generator, which Phase 2 carries over unchanged, on perfect synthetic grids.
  - It does **not** run the branch's live bay selection (WP2 `slot_score`, the planner's entry choice), SLAM or the map frame.
  - Its results therefore say nothing about live behaviour such as the cross-aisle parks.
- **PR #10 vs the branch:** the open PR #10 doesn't include Yu Chang's `contributions/hirsi/mapping/` record. The branch has it because it merged `abdul/paired-trials`.

### Rohan, run replay and localisation check (`jenusan/try-rohan-prs`): correct

- **History:** all nine of Rohan's commits are in the history unchanged, under his name. The merge adds exactly his 10 files. Only the 4 files touched by the adaptation commit differ.
- **Adaptation:**
  - It only adds map-frame support. Odom-frame runs and `mission_frame=odom` runs use the same columns and skip rule as before.
  - No tolerance, anchor, rounding or ordering changed.
- **Old-format runs:** output is byte-identical between his original tools and the adapted tools on 15 old runs (`orig_1` and the 14 `main` runs). The comparison covered the replay PNGs, the snapshot PNGs, the key-moment JSON and text, and the localisation tables, JSON and plots.
- **Map frame:**
  - On all 14 branch runs, every mission-pose sample falls on free cells of the saved map.
  - The mission path stays further from walls than odometry does: for example, 1.83 m against 0.80 m in S5 run 1.
  - On exploration run 1, the original tool draws the path about 1.5 m off; the adapted tool draws it on the ground-truth line.
- **Tests:** the 5 new tests fail against the original scripts, so they guard the change.
  - **Gap:** no test covers the localisation report's `mission_frame=odom` branch or a mixed table.
- **Behaviour notes:**
  - In a table mixing old and map-frame runs, old rows show "–" in the two new columns.
  - New-format odom-mode runs repeat their odometry error in the mission column.
  - On map-frame runs, the first "stopped" key moment can begin later (up to 0.8 s) and change its reason, because the first rows have no mission pose yet.
- **Corrections to its integration note:**
  - The number of rows without a mission pose varies between 0 and 2.
  - The figures it quotes come from `docs/evidence/map-frame/overview` and the S1 start runs, and should say so.

### Yikun, ground-truth recorder (`jenusan/try-yikun-recorder`): faithful port; one design issue to raise with him

- **Every part of his change is present** with the same behaviour at its new location:
  - The truth-file reader moved byte for byte.
  - The recorder and comparison script differ only in imports.
  - The evaluator's options and checks match his.
  - The mission edits are split between `mission.py` and `run_evidence.py`.
  - The only deliberate drop is his root README section.
- **The mission can't see ground truth:** `/parking/evaluation_pose` appears only in the recorder. No navigation or decision code reads `ground_truth.csv`.
- **Map frame intact:** `mission_*` columns and `target_map` are still written. With a truth file built from real branch runs, the evaluator gives identical reports.
- **Launch file:** exactly his change. With `record_ground_truth:=true` the recorder starts and the mission gets the shared run folder; with `false` there is no recorder.
- **Parity:**
  - On his legacy evidence, comparison says `identical`.
  - On 27 of 29 old runs without a truth file, output is byte-identical to `jenusan/s1-start`. The other 2 fail identically, because they have no `result.json`.
- **Tests:** 105 pass.
  - Deliberately breaking 13 key behaviours, one at a time, made the tests fail each time.
  - 4 kinds of breakage were not caught, partly inherited from his tests. One example: a truth subscription added to a different integration file.
- **Design issue, from his rule, not the port:**
  - His rule aligns truth to the row's mission time (`sim_s`), but the logged odometry can lag that by up to 0.95 s (more than 0.1 s on 16% of rows).
  - In a simulated 30 Hz recorder, target errors don't change, but navigation-pose RMSE rises by about 0.02 m and opening positions move by up to 0.18 m.
  - Any recorder stall over 0.5 s makes the whole evaluation fail.
  - Suggested fix to raise with Yikun: align on the odometry stamp.
- **Not verifiable without a live run:** the recorder actually recording, the launch wiring, real recording rate and stalls, and the effect of the timing issue.
- **Corrections to its integration note:**
  - "pyflakes reports nothing" holds only for the changed files.
  - The isolation test covers two files, not all driving code.
  - Question 4 should also mention the opening evidence.

### Review summary

| Branch | Transfer correct? | Open items |
|---|---|---|
| `try-rohan-prs` | Yes | One untested branch in the localisation report; small note fixes |
| `try-rohan-steering` | Yes | Blind spot for opposite-pointing wheels; note cites scratch runs |
| `try-hirsi-trials` | Yes | Results apply to v0.7.4-equivalent code only, not the live bay selection |
| `try-abdullah-trials` | Yes, but incomplete | Batch runner (PR #9) not included and has 5 issues; PR #14 not included |
| `try-yikun-recorder` | Yes | One live run needed; timing issue to raise with Yikun |

## Steering check on the 28 comparison runs

Limits: steering 0.45 rad, wheelbase 1.865 m, so the minimum turning radius is 3.86 m. The tool allows 0.05 m of tolerance before flagging a sample, and it checks the path the car actually drove, not the planned path.

| | main (14 runs, 16,809 samples) | branch (14 runs, 7,152 samples) |
|---|---:|---:|
| Samples over the steering limit | 2 | **0** |
| Samples below the minimum radius | 3 | **0** |
| Highest steering | 0.494 rad | 0.444 rad |
| Tightest turn | 3.45 m | 3.84 m (within tolerance) |

`main`'s violations are in S6 run 3 (2 over the limit, 2 below the radius, tightest 3.45 m) and S5 run 1 (1 sample at 3.80 m). The branch's tightest turns, 3.84 m and 3.85 m in S4 run 1 and S1 run 2, are just under 3.86 m but inside the tolerance, near full lock while reversing. The branch has fewer samples because its runs were shorter.

| Scenario, run | Version | Samples | Max steering (rad) | Over 0.45 rad | Min radius (m) | Below 3.86 m | Turning samples |
|---|---|---:|---:|---:|---:|---:|---:|
| S1 run 1 | main | 1682 | 0.432 | 0 | 4.00 | 0 | 306 |
| S1 run 1 | branch | 199 | 0.426 | 0 | 4.08 | 0 | 151 |
| S1 run 2 | main | 1559 | 0.411 | 0 | 4.13 | 0 | 308 |
| S1 run 2 | branch | 345 | 0.443 | 0 | 3.85 | 0 | 245 |
| S1 run 3 | main | 2078 | 0.427 | 0 | 3.96 | 0 | 399 |
| S1 run 3 | branch | 129 | 0.420 | 0 | 4.11 | 0 | 100 |
| S3 run 1 | main | 1242 | 0.406 | 0 | 4.26 | 0 | 254 |
| S3 run 1 | branch | 464 | 0.418 | 0 | 4.05 | 0 | 157 |
| S3 run 2 | main | 1189 | 0.435 | 0 | 4.00 | 0 | 263 |
| S3 run 2 | branch | 1103 | 0.407 | 0 | 4.25 | 0 | 225 |
| S4 run 1 | main | 1471 | 0.433 | 0 | 4.03 | 0 | 328 |
| S4 run 1 | branch | 242 | 0.444 | 0 | 3.84 | 0 | 75 |
| S4 run 2 | main | 1211 | 0.431 | 0 | 3.99 | 0 | 499 |
| S4 run 2 | branch | 976 | 0.443 | 0 | 3.93 | 0 | 387 |
| S5 run 1 | main | 1073 | 0.449 | 0 | 3.80 | 1 | 480 |
| S5 run 1 | branch | 1457 | 0.406 | 0 | 4.25 | 0 | 316 |
| S5 run 2 | main | 872 | 0.411 | 0 | 4.25 | 0 | 416 |
| S5 run 2 | branch | 222 | 0.420 | 0 | 4.11 | 0 | 105 |
| S6 run 1 | main | 164 | 0.432 | 0 | 3.99 | 0 | 84 |
| S6 run 1 | branch | 227 | 0.428 | 0 | 4.02 | 0 | 65 |
| S6 run 2 | main | 293 | 0.412 | 0 | 4.21 | 0 | 180 |
| S6 run 2 | branch | 191 | 0.425 | 0 | 4.07 | 0 | 90 |
| S6 run 3 | main | 2271 | 0.494 | 2 | 3.45 | 2 | 683 |
| S6 run 3 | branch | 155 | 0.424 | 0 | 4.12 | 0 | 70 |
| overview run 1 | main | 1211 | 0.427 | 0 | 4.19 | 0 | 322 |
| overview run 1 | branch | 649 | 0.417 | 0 | 4.23 | 0 | 318 |
| overview run 2 | main | 493 | 0.406 | 0 | 4.26 | 0 | 169 |
| overview run 2 | branch | 793 | 0.425 | 0 | 4.02 | 0 | 253 |

## Localisation check

The tool was run on the exploration runs and the S1 runs. In exploration, the Markov grid search seeds the particle filter. In scenario starts like S1, the filter isn't used.

What each pose column measures:
- **Navigation pose:** odometry moved by the particle-bounded SLAM alignment.
- **Mission pose:** the pose the branch's car actually tracks, which is SLAM's map frame.
- **On `main`:** the car tracks raw odometry, so its tracked-pose error is the odometry column.

| Run | Outcome | Markov to PF (s) | Markov error (m) | Filter error at handover (m) | Filter error at end (m) | Relocalisations | Navigation pose RMSE (m) | Odometry error at end (m) | Mission pose RMSE (m) | Mission pose error at end (m) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| main overview run 1 | parked | 0.7 | 0.56 | 0.60 | 0.23 | 2 | 0.08 | 0.83 | – | – |
| main overview run 2 | failed | 0.8 | 0.60 | 0.48 | 0.03 | 1 | 0.04 | 0.14 | – | – |
| branch overview run 1 | parked | 0.7 | 0.49 | 0.27 | 0.46 | 1 | 0.18 | 1.78 | 0.16 | 0.27 |
| branch overview run 2 | parked | 0.8 | 0.25 | 0.09 | 0.15 | 0 | 0.09 | 1.13 | 0.09 | 0.11 |
| branch S1 run 1 | parked | – | – | – | – | 0 | – | 0.24 | 0.01 | 0.01 |
| branch S1 run 2 | parked | – | – | – | – | 0 | – | 0.10 | 0.02 | 0.04 |
| branch S1 run 3 | parked | – | – | – | – | 0 | – | 0.15 | 0.01 | 0.00 |
| main S1 run 1 | out of time | – | – | – | – | 0 | – | 0.16 | – | – |
| main S1 run 2 | out of time | – | – | – | – | 0 | – | 0.31 | – | – |
| main S1 run 3 | failed | – | – | – | – | 0 | – | 61.89 | – | – |

Reading it:
- The Markov grid hands over to the particle filter in under a second in every exploration run.
- The filter's own estimate ends 0.03–0.46 m from ground truth.
- The navigation pose stays within 0.04–0.18 m, because it is SLAM with a bounded filter correction.
- On the branch the tracked pose is that accurate; on `main` the car tracks the drifting odometry.
- The 61.89 m odometry error in `main`'s S1 run 3 is not a sensor fault: the car had driven out of the lot (next section).

## Runs that left the car park

Each run's Gazebo ground-truth path was checked against the lot boundary (x ±24 m, y ±20 m). Exploration runs start on the entrance road outside the lot by design, at x −30.9, so they are excluded.

| Run | Left the lot at | Furthest point |
|---|---|---|
| main S1 run 3 | 525.5 s | x −141.7 m, about 117 m west of the lot |
| main S6 run 3 (the Bug 2 run) | 386.6 s | x −318.3 m, y −30.1 m, about 295 m away |
| any branch run | never | inside the lot |

In both cases the car was still surveying after failing to find a bay, and it left through the lot entrance. In S6 run 3 this came after the car rejected its own park (Bug 2). Which survey goals led it out has not been checked yet. Odometry and ground truth diverge strongly during these exits; for S1 run 3 the gap was 62 m at the end.

## Files

| File | Content |
|---|---|
| `steer.md`, `steer.json` | Steering check output for all 28 runs, including per-phase breakdowns in the JSON |
| `loc.md`, `loc.json` | Localisation check output for the exploration and S1 runs |

The runs themselves are in `../main-vs-branch/runs/`. To reproduce, run the tools from the trial branches:
- `scripts/steering_check.py` from `jenusan/try-rohan-steering`
- `scripts/localisation_report.py` from `jenusan/try-rohan-prs`

```bash
python3 -B scripts/steering_check.py ../docs/evidence/main-vs-branch/runs/*/2026* --json steer.json
python3 -B scripts/localisation_report.py ../docs/evidence/main-vs-branch/runs/*overview*/2026* \
    ../docs/evidence/main-vs-branch/runs/*_S1_*/2026* --json loc.json
```
