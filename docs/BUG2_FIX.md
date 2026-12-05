# Bug 2 fix: good parks rejected at the final check

Branch `jenusan/map-frame`. Full details: [MAP_FRAME_CHANGE.md](MAP_FRAME_CHANGE.md).
Original report: [NOTE_good_park_rejected.md](NOTE_good_park_rejected.md).

## The bug

After reversing into a bay and stopping, the car rejected its own park with
`target_no_longer_qualifies_as_parking_bay`. It pulled out and parked again, losing 15–40 s.
This happened in 4 of 6 obvious-bay runs, and the parks also ended 0.2–0.3 m off the bay centre.
The bug was already in v0.7.4; the refactor did not introduce it.

## Cause

Wheel odometry drifted 0.2–0.7 m and up to 5° during the reverse entry. The mission built its map
from scans placed at those drifting poses, so the neighbouring cars appeared twice: once in the
right place and once as a shifted "ghost". At the final check, `validate_park` re-ran the bay
detector (`slot_score`) and failed on the ghost. The car was also tracking its target in the
drifting frame, which is why it ended 0.2–0.3 m off centre.

SLAM Toolbox's pose was accurate to about 1.5 cm the whole time, but the mission did not use it.

## Fix

1. **Root cause (`df671c3`):** the mission builds its map, tracks the car and stores targets in the
   SLAM `map` frame (`"mission_frame": "map"` in `config/parking.json`; `"odom"` restores the old
   behaviour).
2. **Safety net (`4f75066`):** the final check only confirms that the target spot is still clear,
   instead of re-judging the whole bay from inside it.

## Result

| | Before | After |
| --- | --- | --- |
| Obvious-bay runs with a false rejection | 4 of 6 | 0 of 2 live, 0 of 6 replayed offline |
| Time lost per rejection | 15–40 s | none |
| Distance from bay centre | 0.2–0.3 m | 0.05 m in a run that targeted the bay centre |
| Worst pose error during a run | 0.14–0.19 m (odometry) | 0.03 m (map frame) |

With only the map-frame change, the offline replays pass even the original strict re-check, so
the cause is removed, not just hidden. All 86 unit tests and `check_branch.sh` pass. One live
exploration run also parked successfully in the map frame.

## Not covered

- Only two live obvious-bay runs so far; more repeats would make the result solid.
- Bug 1 (an S1 start parks in S6) is unchanged.
- The unexplained S1 clearance failure from the Phase 2 trials has not been re-tested.
