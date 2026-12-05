# Live Gazebo results on main `4454b7d`

| Scenario | Success criterion | Met / logged |
|---|---|---:|
| overview | Parked | 8/11 |
| S1 | Parked | 2/6 |
| S5 | Did not enter the S5 bay | 3/3 |

**Total logged runs: 20.**

## Failure reasons and S5 outcomes

- Overview: 3 failures, all `no_new_reachable_observation_or_verified_bay`.
- S1: 4 timeouts, all `mission_timeout`.
- S5: 2 parked elsewhere and 1 timed out (`mission_timeout`). All 3 avoided the S5 bay.

## Caveats

- Reported, no logs — Yikun reported M1 and M2 parked in about 9 minutes each, and M3 and M4 parked in about 5 minutes each. All four are excluded. Timing basis, scenarios and exact commits are unconfirmed.
- Pose errors occupy separate columns for Gazebo ground truth and robot self-estimates. Blank error cells mean no value was available.
- The logged evidence shows no exercise of the final-pose versus swept-path comparison near the S5 zone. Part B confirms zero near-zone comparison events in both runs. The earlier S5 summary shows zero method acceptances, with raw near-zone event coverage unconfirmed.
- Abdullah’s PR #14 documents six headless trials on simulator baseline `4454b7d` with runner `a88b7ac`. Its summary supplies wall-clock times. The runner uses the launcher default of `explore`. Simulation times and errors are unconfirmed.
- The three earlier VM trials ran from the v0.7.4 release archive. All 76 files tracked under `parking_lot_sim` at `4454b7d` match the archive byte for byte. Their run checkout SHA is unconfirmed. Outcomes come from saved terminal evidence. The live VM report and original run folders were inaccessible, so the earlier S1 and S5 timestamp IDs and their additional pose metrics remain unconfirmed. Part B uses report folder labels as IDs.
- The additional Yikun result records the terminal outcome, simulation time and course mode. Yikun reported the commit at 14:16 on 5 Dec. The run ID and GUI state are unconfirmed, and the overview scenario was supplied with the result.
- `mission_timeout` is recorded as timeout, including when the mission result used a terminal status of failed.

## PR #8 run excluded from main totals

- `20261205T125723_440577Z` on `c9e0fff` parked in 268.7 s of simulation time. Gazebo error was 0.245415 m and 2.352292°.
