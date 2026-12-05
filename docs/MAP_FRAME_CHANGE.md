# Running the mission in the SLAM map frame

Branch `jenusan/map-frame`, from `jenusan/phase2-modularisation` (`2c4229f`). Three commits:

| Commit | Change |
| --- | --- |
| `4f75066` | At the end of a scenario park, check that the target footprint is still clear instead of re-scoring the bay from inside it |
| `df671c3` | Build the occupancy grid, track the vehicle and store targets in the SLAM `map` frame instead of raw wheel odometry (`mission_frame` setting) |
| `6425ef3` | Fetch SLAM's correction before inserting scans. Without it the mission never started in the map frame (found by the first live run) |

## 1. The problem

The car reversed into a bay, stopped well aligned, and then rejected its own park with
`target_no_longer_qualifies_as_parking_bay`. It pulled out and tried again, which cost 15–40 s
(see `NOTE_good_park_rejected.md`). This happened in 4 of the 6 obvious-bay test runs.

### Cause: odometry drift leaves ghost cars in the map

Before this change the mission built its own occupancy grid in the `odom` frame. Each lidar scan
was placed at the pose that **wheel odometry** reported. Odometry drifts, especially while reversing
on a steered arc. When the drifted pose is used, later scans place the neighbouring cars somewhere
other than where earlier scans put them, so the grid holds two copies of each neighbour.

When the car stopped, `validate_park` ran the full bay detector (`slot_score`) on the target again.
It found the ghost copy of a neighbour 1.65 m from the car instead of the real one at 2.45 m. Its
end-of-car and flank-length tests then failed on the ghost.

### Evidence

I replayed the six logged obvious-bay runs through the offline lidar simulator
(`handoff/obvious_world/offline_bay_check.py`), driving the logged Gazebo trajectory and placing
each scan at the pose the mission would have used.

| Run | Odometry error at the check | SLAM pose error | Live result | Replay, scans at odometry pose | Replay, scans at SLAM pose |
| --- | --- | --- | --- | --- | --- |
| orig_1 | 0.305 m, 2.5° | 0.014 m, 0.2° | rejected | rejected | accepted |
| orig_2 | 0.256 m, 2.3° | 0.016 m, 0.1° | rejected | rejected | accepted |
| orig_3 | 0.678 m, 5.4° | 0.012 m, 0.2° | rejected | rejected | accepted |
| modular_2 | 0.245 m, 0.7° | 0.015 m, 0.0° | rejected | rejected | accepted |
| modular_1 | 0.243 m, 1.8° | 0.016 m, 0.2° | accepted | accepted | accepted |
| modular_3 | 0.208 m, 1.7° | 0.012 m, 0.1° | accepted | accepted | accepted |

- The odometry replay matches the live outcome in all six runs. Placing scans at the SLAM pose
  removes every false rejection, even with the original strict re-score.
- SLAM Toolbox already knew the pose to about 1.5 cm. The mission simply did not use it for its
  own map or for tracking.
- The same drift explains why parks ended 0.2–0.3 m off the bay centre. The car reached its target
  *in odometry coordinates*, and odometry was 0.2–0.3 m wrong.

## 2. What changed

### Commit `4f75066`: final check (safety net)

`BayAssessor.target_still_clear()` checks that the target footprint plus margin is unoccupied and
at least 94 % observed free. `validate_park` uses it in scenario runs instead of re-running
`slot_score`. The bay was already accepted from the aisle, so at the end only the target spot
can have changed. Exploration runs keep their existing check (`observed_parking_pose`).

### Commit `df671c3`: map frame

A new setting in `config/parking.json`, `"mission_frame": "map"` (default when absent: `"odom"`,
the v0.7.4 behaviour).

| Part | Before (`odom`) | After (`map`) |
| --- | --- | --- |
| Scan evidence grid, motion history, wall scans | Scan pose from TF `odom ← lidar` | Same pose, moved into `map` by SLAM's latest `map ← odom` correction |
| Vehicle pose used for tracking and decisions | `/odom` | `/odom` moved into `map` by the same correction |
| Targets, paths, Nav2 requests | `odom` (exploration) / converted to `map` (scenario) | `map` in both modes |
| Exploration planning costmap (Nav2) | `global_frame: odom` | `global_frame: map` |
| SLAM map merged into unseen cells | Aligned with `map ← odom` | Read directly (already the same frame) |
| Markov grid / particle filter | Tracks the odom pose | **Unchanged**: still tracks the odom pose and still gates bay confirmation |
| `result.json` target | `target_odom` | `target_map` |
| `run.csv` | — | New columns `mission_frame`, `mission_x/y/heading` |
| Evaluator | Anchors `target_odom` on `odom_x/y/heading` | Also anchors `target_map` on `mission_x/y/heading` |

The scan and the vehicle pose use the same correction, so the grid and the pose always agree.
When SLAM corrects by 5 cm or more in one step, the mission logs a `map_frame_correction` event
with its size. That records whether the main risk below happens.

Not changed: the guard, WP2's bay geometry and thresholds, WP3's planner and swept-path check,
the controller, and the use of ground truth (still evaluator only).

### Tests

- 86 unit tests pass (81 before; 5 new test cases, one of them extended to cover the startup fix): the end-of-park clearance check (2), the frame conversion
  and correction logging, the navigation frame and result key per mode, and SLAM-map merging
  without odometry alignment in the map frame.
- `handoff/tools/check_branch.sh` passes: 37 modules import, scenarios and launch arguments
  check out, and the evaluator output is identical on the reference run.

### Live results

Headless Gazebo runs with pedestrians off, all with `mission_frame: map` unless stated. Each was
limited to 420 s of wall-clock time (700 s for the overview), with two runs in parallel at a
time. "Pose error" is the worst distance from the ground-truth pose during the run.

| Run | Result | False rejections at the final check | Worst odometry error | Worst mission-pose error |
| --- | --- | --- | --- | --- |
| Obvious bay 1 | Parked in S1 at 52.8 s, scored PASS, 0.09 m from target | 0 (one tracking-error retry earlier) | 0.19 m | 0.03 m |
| Obvious bay 2 | Parked in S1 at 34.6 s, scored PASS, 0.05 m off bay centre | 0 | 0.14 m | 0.03 m |
| Overview exploration | Parked in S6 at 256 s, 0.157 m / 0.2° error, no contact, min. clearance 0.160 m | 0 | 1.26 m | 0.14 m |
| S1, standard world (×2) | No park before the time limit (362 s and 355 s sim); first candidate found at 339 s in the second run | — | — | — |
| S1, standard world, **`mission_frame: odom` control** | No park before the time limit (358 s sim); first candidate found at 358 s | — | — | — |

- **Obvious bay:** the earlier odometry-frame runs rejected a good park in 4 of 6 runs. These
  two had none and finished close to the bay centre.
- **Exploration:** the earlier odometry-frame run on this branch (`f2db96c`) also parked in S6, at
  169 s with 0.215 m error and 0.171 m clearance. One run each is not enough to compare times.
  SLAM made one correction of 5 cm or more during the run (6 cm, 0.6°).
- **S1 in the standard world** wanders in both frames, which matches the known v0.7.4 behaviour
  (the car leaves S1 and finds the S6 area). The odometry control behaved the same, so this is
  not caused by the change. A longer time limit is needed to see these runs finish.
- In every run the mission pose was 5–10× more accurate than raw odometry.

Each run's `result.json`, `decisions.jsonl` and `run.csv` are in `docs/evidence/map-frame/`
(`s1_odom` is the odometry control).

## 3. Risks and open points

- **SLAM correction jumps.** SLAM Toolbox updates its correction after every 0.2 m of travel or
  0.15 rad of turn. Each update can shift the pose in a small step. Evidence already in the grid
  keeps the correction it was inserted with. If `map_frame_correction` events show large jumps,
  the grid should forget evidence older than a few seconds, or be rebuilt after a large jump.
- **More live runs are needed.** One exploration run and two obvious-bay runs passed; the
  standard-world S1 runs need a longer time limit before they show anything.
- **Replay traces must be re-recorded.** The Phase 2 parity traces were recorded in the odom frame,
  so they no longer apply with `mission_frame: map`. Setting `"mission_frame": "odom"` restores
  the old behaviour exactly.
- **The particle filter is not the pose source.** It still only decides whether localisation is
  trusted enough to confirm a bay. Using it as the pose source would be a separate change.
- **WP5 (Yu Chang) owns mapping and localisation.** This change touches the integration layer and
  `WorldModel`, so it should be reviewed with them.

## 4. What this means for the research question

> *Does checking both the final parking position and the reverse-entry path lead to more reliable
> parking-space decisions than checking the final position alone?* Controlled changes in vehicle
> angle, gap dimensions and approach clearance make this testable.

**The question, the two methods and the controlled variables are unchanged.** This is shared
infrastructure, the same for both methods.

**It makes the comparison valid:**

1. **The proposal describes a SLAM-based system.** Before this change, the bay assessment read a
   map built from raw wheel odometry, and SLAM only filled cells the scans had not seen. Now the
   assessment reads a map in the SLAM frame, as the proposal's pipeline describes
   (LiDAR + odometry → SLAM map and pose → space assessment).
2. **The drift was larger than the effects being measured.** The planned sweeps move gap width,
   vehicle angle and approach clearance across the accept/reject limit, where the margins are a
   few centimetres (for example 0.05 m per side at entry). Odometry drifted 0.2–0.7 m and up to
   5° in a single reverse entry. Near the limit, decisions would have depended on how much the
   wheels slipped in that run, not on the scene.
3. **The drift biased the comparison against the full method.** The path check reads approach
   clearance off the map. Ghost copies of neighbours in the approach make it reject spaces that are
   actually safe. That would count as an "unnecessary rejection" for the full method and make
   final-position-only checking look better than it is.
4. **The final-park check is not part of the comparison.** `validate_park` runs after the car has
   parked, so the end-of-park change does not alter either method's accept/reject decision.

**What to report:**

- In the methods: *"Occupancy evidence and vehicle pose are expressed in the SLAM map frame. In
  pilot runs, raw wheel odometry drifted 0.2–0.7 m during reverse entry and produced spurious
  boundaries that caused false rejections."*
- The pilot table in section 1 can be shown as a preliminary finding.
- Collect all trial data with `mission_frame: map` and never mix it with earlier runs.
- If an uncertainty-scaled margin arm is added later, SLAM's small pose error leaves little for a
  pose-uncertainty term to do. That would need to be stated, or tested with deliberately noisier
  odometry.
