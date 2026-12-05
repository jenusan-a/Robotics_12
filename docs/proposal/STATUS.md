# Status against the proposal and supervisor feedback

As of 2026-12-05, branch `jenusan/map-frame`. Sources: [proposal.md](proposal.md),
[supervisor_feedback.md](supervisor_feedback.md), the code, and the teammate branches on `origin`.

## Summary

The **system** is largely built: SLAM mapping, map-based bay detection, a steering-limited reverse
planner with a swept-path check, tracking, stopping and a state machine all run end to end in
Gazebo. The **research** part is mostly not done in the live system: there is no switch to run
the final-position-only baseline, no near-boundary scene sweeps, no repeated paired trials, and no
uncertainty-aware margins. Abdulrahman Hirsi's offline harness already produces a first version of the central
comparison, which is the strongest starting point for the results.

## 1. System (proposal sections 2–3)

| Item | Status | Where / evidence |
| --- | --- | --- |
| SLAM mapping and pose | Done | SLAM Toolbox; the mission now uses the SLAM map frame (`docs/MAP_FRAME_CHANGE.md`) |
| Taught localisation algorithm | Done, exploration mode only | `wp5_mapping/localization.py`: Markov grid → particle filter. It gates bay confirmation; it is not the pose source |
| Candidates from the sensor map, not predefined | Done | `wp2_space_assessment/candidates.py`, `assessment.py`. Ground truth is read only by WP1/WP4 scripts, but no test enforces this |
| Footprint and clearance assessment | Done | `slot_score`, `observed_parking_pose`, `measure_opening` |
| Steering limits and non-holonomic planning | Done | Nav2 Smac Hybrid with Reeds–Shepp, minimum radius 4.75 m; own reverse arcs bounded by the same radius |
| Swept-path collision check | Done | `wp3_manoeuvre/swept_path.py` `audit_path` |
| Tracking control | Done | `wp6_control` (`PathFollower`, `Supervisor`) |
| Supervisory state machine | Done | `wp6_control/state_machine.py` |
| Live obstacle stopping | Done | `wp6_control/guard.py`, `safety.py` (`can_stop`, `MovingReturns`) |
| "Unobserved space requires more sensing" | Partly | `PENDING_UNOBSERVED`-style handling exists in places; no deliberate observation manoeuvre |
| MVP: map, assess, park, reject | Done | Exploration run parks in S6; obvious-bay runs pass; S3/S5 rejections exist |
| Optional extension: crossing obstacle / newly occupied target | Partly | Moving-obstacle bay rejection and the guard exist; S2 pedestrian case recorded on `origin/wp6/state-machine` |

## 2. Research comparison (proposal sections 1 and 4)

| Item | Status | Notes |
| --- | --- | --- |
| Final-position-only baseline in the live system | **Not done** | The mission always runs the full check. `final_pose_only=True` in the logs is only a label |
| Offline paired comparison of both methods | **Done offline (Hirsi)** | `origin/abdul/paired-trials`, commit `abdb50b`: `scripts/offline_decisions.py`, `offline_results/summary.md`. Pooled zero-noise result: final-only 2/6 unsafe accepts, 0/5 unnecessary rejects; full check 0/6 unsafe, 3/5 unnecessary rejects |
| Independent reference labels | Done offline (Hirsi) | `offline_results/reference_labels.json` |
| Near-boundary cases (feedback ask 4) | **Partly** | Hirsi's B1–B5 widen S3 and move S5's approach cars. Not yet in Gazebo, and only one variable at a time |
| Controlled vehicle angle, gap size, approach clearance | **Partly** | S1–S6 are fixed scenes; the scene generator is not parameterised for sweeps |
| Repeated paired live trials and metric logging | **Partly** | `evaluate_run.py` computes contacts, clearance, pose error, time. Trial scripts exist only for S3 (`origin/abdullah/batch-runner`). No batch runner over scenes × methods |
| Margins and tolerances fixed before testing | Not done | Some values are still placeholders (`min_front_room_m` 3.3 m in WP2 `TODO.md`) |

## 3. Uncertainty (supervisor feedback, ask 1)

| Item | Status | Notes |
| --- | --- | --- |
| Margins that grow with map/pose uncertainty | **Not done** | All margins are fixed (`parking_clearance_m` 0.10 m) |
| Offline robustness to pose/map noise | Done offline (Hirsi) | Low/high noise perturbations; final-only unsafe-accept rate stays ~1/3 under noise, full check stays 0 |
| Quantified pose and map error | Partly | `MAP_FRAME_CHANGE.md`: odometry drifted 0.2–1.26 m, SLAM pose within 0.03–0.14 m. No map-boundary error measurement yet |

## 4. Known issues

| Issue | Status |
| --- | --- |
| Bug 2: good parks rejected at the final check | Fixed on `jenusan/map-frame` (`docs/BUG2_FIX.md`) |
| S1 start: car does not park in S1 and searches ~340 s | Diagnosed, not fixed. S1 is an ACCEPT bay as built (`parking_scenarios.json`; the REJECT text in `scene_scenarios.py` is stale) and Hirsi's labeller agrees. Cause: the spawn is past the bay, and the curb guard (`ground_coverage`) is off in scenario mode, so every north-row bay looks like a through-lane |
| S2/S3 not detected by the WP2 detector (old branch) | Open (`TODO.md`); `origin/abdul/mapping` has a `row_line` fix for S3 |
| One S1 clearance failure in Phase 2 trials | Unexplained; not re-tested since the map-frame change |
| Low-lidar `unobserved_ground` survey vetoes | Open (`PROPOSED_FIX_EXPLORATION_STALL.md`) |

## 5. What needs to be done, in order

1. **Settle the reference labels for S1–S6** against the as-built worlds, and fix the S1 detection
   problem (curb guard, spawn or look-behind). Every result depends on these.
2. **Add a method switch to the live system** (`assessment_method: final_only | full`), so both
   methods run on the same maps, scenes and starts. Unsafe baseline accepts must be stopped by the
   guard or judged offline, as the proposal says.
3. **Parameterise the scene generator** for vehicle angle, gap width and approach clearance, and
   build a set of near-boundary scenes around each threshold (feedback ask 4).
4. **Freeze margins and success tolerances** before trials, including `min_front_room_m` and
   `entry_margin_m`.
5. **Build a batch trial runner** (scenes × methods × seeds) on top of `quick_sim_par.sh` and
   `evaluate_run.py`; merge Hirsi's offline harness and Abdullah's S3 trial scripts into the
   Phase 2 layout.
6. **Uncertainty-aware margins (optional third arm).** Widen margins where boundaries were seen
   from far away, from few beams, or not at all (occluded corners), and add a pose term from the
   particle spread or SLAM covariance. Compare against the fixed margin on the near-boundary set.
   With the SLAM map frame, pose error is small, so boundary confidence will matter most.
7. **Quantify map-boundary error** against ground truth at decision time (proposal "estimation"
   measures; Yu Chang's WP5 task).
8. **Merge and review**: `jenusan/map-frame` into the Phase 2 line, re-record replay traces, and
   get WP5 sign-off.
9. **Report**: methods (map frame, margins, labels), offline and live results, near-boundary
   analysis, and the limitations above.
