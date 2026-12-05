# Before collecting results: to do

Written 5 December 2026, from `jenusan/s1-start` at `432eb43` (Phase 2, map frame, S1 start, cross-aisle fix).

**Short answer:** the driving code is a good starting point. It is not yet ready for collecting results, because the runs can't show *why* a bay was rejected, and several scenarios and tools aren't covered.

## Ready now

| | Evidence |
|---|---|
| Parks where it should | S1, S6, exploration: 8/8 before the fix, 3/3 after |
| Doesn't park in bad bays | S3, S4, S5: never in the bad bay, before or after the fix |
| Cross-aisle bug | Fixed: 0/3 after against 3/6 before (1 run each) |
| Accuracy | 0.03–0.10 m final error, no contact |
| Steering | No limit violations in 14 runs (`steering_check.py`) |
| Localisation | Tracked pose within 0.01–0.16 m of ground truth |
| Code | Modular by work package; all tests pass; architecture rules enforced |
| Teammates' tools | All five transfers reviewed as correct (`docs/evidence/tools-on-branch/README.md`) |

## To do, in order

### 1. Log why each candidate bay is rejected (most important)
- [ ] Log an event for every candidate `slot_score` rejects, with the pose and reason (no neighbour, low neighbour, through-lane, crosses aisle, too narrow). The rejection happens in `parking_system/wp2_space_assessment/candidates.py:106` and is not logged at present.
- [ ] Score each reject run on whether the target bay was assessed, and the reason it was rejected, not only "did not park there".
- [ ] Check the `comparison` event (final-pose-only against full path) is logged for the target bay in S5, the headline research case.

Why it matters:
- In the S3, S4 and S5 runs, the decision logs contain no event about the scenario's own bay. That covers all 6 `main` runs, 5 of 6 earlier branch runs and all 3 runs with the fix. The car parked elsewhere and was scored correct, but "assessed and rejected for the right reason" can't be told apart from "never looked at it".
- Only one run logged the research case: branch S5 run 1 at 10.8 s, where the final-pose check accepted the S5 bay and the swept-path check rejected it (`occupied_sweep`).

### 2. Test the scenarios not yet covered
- [ ] **S6 with pedestrians.** Expected: wait while blocked. Every branch run used `pedestrians:=false`, so the waiting behaviour has never been tested on the branch.
- [ ] **S2** (inward-angled cars, REJECT). It has never been run on either version.
- [ ] One run of each with the GUI on. All branch runs so far are headless.

### 3. Put the evaluation tools on this branch
- [ ] Merge the five integration branches: `try-rohan-prs`, `try-rohan-steering`, `try-hirsi-trials`, `try-abdullah-trials`, `try-yikun-recorder`. A dry run merged all five cleanly.
- [ ] Add Abdullah's batch runner (PR #9), with these fixes:
  - score each outcome against the scenario's expected label, so correct rejections count as passes;
  - give the mission timeout and the wall-clock timeout separate statuses;
  - stop Gazebo when the runner is killed (SIGTERM or SIGHUP);
  - handle a second Ctrl+C during cleanup;
  - fix the test's import path;
  - add the boundary-case IDs.
- [ ] Bring in PR #14 (Abdullah's record, his B1–B5 design and the live baseline) as a record.
- [ ] Fix the small inaccuracies the reviews found in the `docs/integration/*.md` notes.

### 4. Boundary cases
- [ ] Port `jenusan/boundary-generator` (built on `main`) to this branch.
- [ ] Run each of the 6 cases (GW-2, GW-1, GW+1, GW+2, GE-1, GE+1) once in Gazebo.
- [ ] Decide what to do about the neighbour cars overlapping the filler cars (up to 0.5 m in the GE cases).

### 5. Ground truth
- [ ] One live run of `try-yikun-recorder`.
- [ ] Agree with Yikun on aligning truth to the odometry stamp instead of mission time. Odometry lags mission time by up to 0.95 s; that shifts localisation error by about 0.02 m and opening positions by up to 0.18 m.

### 6. Results campaign (after 1–5)
- [ ] About 5 repeats of S1–S6, the exploration run and the boundary cases, run by the batch runner and scored by one evaluator.
- [ ] Report, for both methods, how often each makes the right decision, unsafe accepts, unnecessary rejects, time to park, final error and clearance.
- [ ] Note in the report's limitations:
  - The tall-neighbour rule rejects a real bay whose only neighbour is a low wall or kerb.
  - The full check's entry search has a limit of about 3.34 m, which is a property of the method, not a feasibility boundary.

## Known differences from `main` (for context)
- In 28 paired runs, `main` parked correctly in 3 of 8 accept runs against 8 of 8 for the branch. S1 failed every time on `main` (goals off the map).
- Today on this machine, `main`'s default demo parked 0 of 6 times (3 GUI, 3 headless). Earlier, across runs by us, Yikun and Abdullah, it parked 7 of 8 headless.
- Details: `docs/evidence/main-vs-branch/README.md` and `docs/evidence/tools-on-branch/README.md`.
