# main vs jenusan/s1-start: paired live comparison

Run on 5 December 2026, 17:20–18:45. 28 Gazebo runs, 14 per version.

## Summary

- **Parking where it should:** the branch parked in the right bay in **8 of 8** accept runs (S1, S6, exploration). `main` managed **3 of 8**.
- **S1:** `main` never parked in S1 (0 of 3, all ran out of time). The branch parked every time (3 of 3, 35–93 s).
- **Bad bays:** neither version ever parked in a bad bay (S3, S4, S5).
- **New false accept on the branch:** in **3 of 6** reject runs it parked in the east cross-aisle at the end of centre row C. The cause is the curb-guard change in `7665d6e` (see [Cross-aisle parks](#cross-aisle-parks)).
- **Pose and errors:** the branch had about half `main`'s final position error (0.085 vs 0.150 m mean), no false rejections at the final check (`main`: 2), and fewer interruptions and tracking errors.

## Versions

| Label | Commit | What it is |
|---|---|---|
| `main` | `33e7b71` (origin/main) | v0.7.4 + Rohan's PRs #11, #12. The S1 world and configs were copied from the branch so both use the same S1 start |
| branch | `7665d6e` (`jenusan/s1-start`) | Phase 2 modularisation + Bug 2 safety net + SLAM map frame + curb guard in scenario mode + S1 start at x −18 |

## Method

- **Pairing:** each scenario repeat ran `main` and the branch **at the same time** on one machine, with four simulations at once in two pairs. Both versions therefore shared the same load.
- **Settings:** headless, `pedestrians:=false`, default course mode. Wall-clock limit 720 s per run, or 1000 s for the overview. Each run is isolated, with its own ROS domain and Gazebo partition (`handoff/tools/quick_sim_par.sh`).
- **Scoring:** every run was scored by one evaluator, the branch's `scripts/evaluate_run.py`, which reads both result formats. On the reference run it gives output identical to `main`'s evaluator.
- **Correct outcome:**
  - **S1 and S6:** park in that bay.
  - **Overview:** park in any reference bay.
  - **S3, S4 and S5:** do not park in that bay. Parking in another reference bay also counts as correct.
- **Repeats:** S1, S6 ×3; S3, S4, S5, overview ×2.

**Caveats**
- Four simulations at once slow Gazebo down. Absolute times and failure rates are probably worse than for single runs, for both versions. That may explain why single GUI runs of `main` look better.
- 2–3 runs per scenario are enough for the large differences (completion, false rejections, cross-aisle parks). They are not enough for time or heading.
- "Out of time" means the wall-clock limit stopped the launch. "No result (stopped)" means it stopped before `result.json` was written. Neither version parked in those runs.

## Results by outcome

**Accept scenarios: S1, S6, exploration (8 runs each)**

| | main | branch |
|---|---:|---:|
| Parked in the right bay | 3 | **8** |
| S1 | 0 of 3 | 3 of 3 |
| S6 | 2 of 3 | 3 of 3 |
| Exploration (overview) | 1 of 2 | 2 of 2 |
| Time to park, median (range) | 81 s (46–355) | 65 s (35–255) |

**Reject scenarios: S3, S4, S5 (6 runs each)**

| | main | branch |
|---|---:|---:|
| Parked in the bad bay | 0 | 0 |
| Parked in another reference bay (S6) | 3 | 1 |
| Did not park | 3 | 2 |
| Parked in the cross-aisle | 0 | **3** |

**Quality and errors (all runs)**

| | main | branch |
|---|---:|---:|
| Final position error, mean / median / worst (parked runs) | 0.150 / 0.130 / 0.253 m | 0.085 / 0.075 / 0.154 m |
| Heading error, mean | 2.0° | 1.9° |
| False rejections at the final check (`target_no_longer_qualifies_as_parking_bay`) | 2 | 0 |
| Interruptions per run, mean | 2.9 | 0.9 |
| Tracking errors, total | 17 | 7 |
| Runs with zero sampled clearance while driving | 9 of 12 | 3 of 14 |
| Chassis contact reported by Gazebo | 0 | 0 |

Notes on the measures:
- **Position error** is the final rear-axle position against the run's own target, measured with Gazebo ground truth.
- **Zero sampled clearance** means the evaluator's enlarged, steering-widened outline of the car touched a parked car's outline at some point in the run. This happened mostly while surveying past cars that stick out into the aisle (S4's angled cars, `car_south_filler_6`). Gazebo reported no actual contact in any run.

## Per-run results

| Scenario | Run | Version | Status | Time (s) | Bay matched | Pos. error (m) | Heading (°) | Min. clearance (m) | Final-check rejections | Interruptions |
|---|---|---|---|---:|---|---:|---:|---:|---:|---:|
| S1 | 1 | main | out of time | 539 | – | – | – | 0.00 | 0 | 2 |
| S1 | 1 | branch | parked | 55 | S1 | 0.154 | 1.58 | 0.30 | 0 | 1 |
| S1 | 2 | main | out of time | 538 | – | – | – | 0.00 | 0 | 1 |
| S1 | 2 | branch | parked | 93 | S1 | 0.075 | 5.61 | 0.50 | 0 | 2 |
| S1 | 3 | main | failed (mission_timeout) | 651 | – | – | – | 0.00 | 0 | 2 |
| S1 | 3 | branch | parked | 35 | S1 | 0.071 | 0.04 | 0.42 | 0 | 0 |
| S6 | 1 | main | parked | 46 | S6 | 0.253 | 0.36 | 0.12 | 0 | 0 |
| S6 | 1 | branch | parked | 73 | S6 | 0.034 | 0.09 | 0.30 | 0 | 0 |
| S6 | 2 | main | parked | 81 | S6 | 0.119 | 3.95 | 0.54 | 0 | 1 |
| S6 | 2 | branch | parked | 57 | S6 | 0.116 | 0.58 | 0.53 | 0 | 1 |
| S6 | 3 | main | no result (stopped) | – | – | – | – | – | 1 | 9 |
| S6 | 3 | branch | parked | 47 | S6 | 0.055 | 1.26 | 0.53 | 0 | 0 |
| overview | 1 | main | parked | 355 | S6 | 0.086 | 2.27 | 0.00 | 0 | 7 |
| overview | 1 | branch | parked | 200 | S6 | 0.054 | 1.36 | 0.10 | 0 | 1 |
| overview | 2 | main | failed (no_new_reachable_observation_or_verified_bay) | 130 | – | – | – | 0.00 | 0 | 2 |
| overview | 2 | branch | parked | 255 | S6 | 0.091 | 5.13 | 0.18 | 0 | 3 |
| S3 | 1 | main | out of time | 378 | – | – | – | 0.00 | 0 | 1 |
| S3 | 1 | branch | parked | 135 | cross-aisle | 0.100 | 0.96 | 0.00 | 0 | 1 |
| S3 | 2 | main | no result (stopped) | – | – | – | – | – | 0 | 1 |
| S3 | 2 | branch | out of time | 374 | – | – | – | 0.00 | 0 | 1 |
| S4 | 1 | main | out of time | 471 | – | – | – | 0.20 | 0 | 2 |
| S4 | 1 | branch | parked | 68 | cross-aisle | 0.096 | 2.36 | 0.35 | 0 | 0 |
| S4 | 2 | main | parked | 332 | S6 | 0.205 | 0.91 | 0.00 | 0 | 3 |
| S4 | 2 | branch | parked | 285 | S6 | 0.119 | 1.56 | 0.00 | 0 | 2 |
| S5 | 1 | main | parked | 290 | S6 | 0.142 | 0.27 | 0.00 | 1 | 5 |
| S5 | 1 | branch | out of time | 503 | – | – | – | 0.09 | 0 | 1 |
| S5 | 2 | main | parked | 235 | S6 | 0.098 | 4.33 | 0.00 | 0 | 4 |
| S5 | 2 | branch | parked | 61 | cross-aisle | 0.107 | 0.10 | 0.04 | 0 | 0 |

`main` S6 run 3 is Bug 2 happening live. At 65 s it reversed into S6, rejected its own park with `target_no_longer_qualifies_as_parking_bay`, pulled out, and never found a bay again before the time limit.

## Cross-aisle parks

![Top view of the lot with the two cross-aisle parks](cross_aisle.png)

**Where:** three branch runs (S3 run 1, S4 run 1, S5 run 2) parked at x 18.4–19.9, y −2.0 to −2.7. That is just past the last car of centre row C (C12, x 15.4), in the east cross-aisle joining the north and south aisles. It is not a reference bay. S4 run 2 also accepted the same spot at 57 s but went on to park in S6. On `main`, the spot never became a parking candidate in any run.

**Cause, confirmed offline** (`scripts/replay_guard.py`): the script replays each run's logged ground-truth path through simulated lidars up to the decision, then scores the accepted spot both ways.

| Run | Guard off (as on `main`) | Guard on (branch) |
|---|---|---|
| S4 run 1, (18.40, −2.57) | through-lane, rejected | accepted |
| S3 run 1, (19.22, −2.68) | through-lane, rejected | accepted |
| S4 run 2, (18.38, −2.62) | through-lane, rejected | accepted |

The mechanism:
- Commit `7665d6e` enabled `ground_coverage` for scenario-mode snapshots. With it on, `open_through()` treats a spot as a through-lane only if the low lidars have seen ground both in front of and behind it.
- Behind the row-end spot, at y ≈ 0, is beyond the low lidars' 6 m reach, so the spot passes.
- The east "neighbour" `slot_score` finds is the 0.5 m perimeter wall at x ≈ 24. The 1.15 m roof lidar sees over it, and the low lidars see only a car-length stretch of it.

**Candidate fixes tested offline:**

| Fix | Cross-aisle spot | S1 |
|---|---|---|
| Treat an unseen far side as unknown rather than curb-backed | rejected | broken: S1's curb is 6.9 m away, beyond low-lidar range |
| Neighbours must be car-length, not a long wall | still accepted: the wall is only partly seen | kept |
| **Both neighbours must be seen by the roof lidar (vehicle height)** (`scripts/tall_rule.py`) | **rejected in all 3** | **kept in all 3, at the same decision moment (1.3, 3.5, 1.3 s)** |

Limits of the tall-neighbour fix:
- The offline replay did not reproduce the branch's live S5 and S6 decisions, so the fix needs live runs before it counts. At S6, both roof-lidar neighbours are present, so the new condition would not block it.
- It would also reject a real bay whose only neighbour is a low wall, kerb or island. None of the reference bays here are like that, but it belongs in the report's limitations.

## Files

| Path | Content |
|---|---|
| `runs/<version>_<scenario>_<run>/` | `launch.log` and the run folder (`run.csv`, `decisions.jsonl`, `result.json` where written, `parking_map.pgm/.yaml`) |
| `scores.json` | Per-run scores produced by `scripts/score.py` |
| `cross_aisle.png` | Top view above, made by `scripts/lotmap.py` from scene ground truth and the runs' ground-truth paths |
| `scripts/run_matrix.sh` | The paired runner (two pairs at a time; `main` and the branch side by side) |
| `scripts/score.py` | Scores every run with one evaluator |
| `scripts/replay_guard.py`, `scripts/tall_rule.py` | Offline replays for the cross-aisle cause and the tall-neighbour fix (use `handoff/obvious_world/offline_bay_check.py`) |

The scripts are kept as they were run. They contain absolute paths to the session's scratch directory and the two worktrees (`cmp-main` and `cmp-mine`), so adjust those paths before re-running them.

To score again from the branch's `parking_lot_sim`:

```bash
python3 -B ../docs/evidence/main-vs-branch/scripts/score.py ../docs/evidence/main-vs-branch/runs . scores.json
```
