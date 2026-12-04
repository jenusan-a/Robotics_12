# WP6: state machine and decisions

Owner: Yikun Yang (`yikun79`). This branch implements the decision core and its
WP2 adapter. It does not contain a ROS executor, trajectory tracking, an obstacle
detector or a localization implementation. End-to-end Gazebo integration is pending
coordination with the planner/control and mapping/localization owners.

## Dependencies

The branch starts at `c2d2fee` (`wp2/find-bays`) because `find_bays()` is not yet
in the current `main`. That existing WP2 implementation is Jenusan's work.
Merge its dependency before, or together with, this branch.

`BayObserver` calls `find_bays(grid, pose, aisle_yaw, vehicle, cfg, known=...)`
once per new map timestamp. It keeps returned IDs and decisions. While the state
machine observes a selected bay, the adapter also calls `assess()` on that bay:
a cached `ACCEPT` is not sufficient evidence that it remains clear after stopping.

## Flow

```mermaid
stateDiagram-v2
    [*] --> SEARCHING
    SEARCHING --> STOPPING: candidate with a target
    STOPPING --> OBSERVING: measured standstill
    OBSERVING --> PLANNING: fresh ACCEPT after observation
    OBSERVING --> SEARCHING: rejection or timeout
    PLANNING --> EXECUTING: matching checked path
    PLANNING --> SEARCHING: unsafe path or timeout
    EXECUTING --> VERIFYING: matching completion feedback
    VERIFYING --> PARKED: goal tolerance and stable standstill
    VERIFYING --> SEARCHING: final pose invalid or timeout
    EXECUTING --> BLOCKED: obstacle stop; cancel path
    BLOCKED --> STOPPING: clear; reassess and replan
```

The obstacle/stale-data gates apply before normal transitions, including while
searching or verifying. Emergency stops and simulation clock resets latch `FAILED`;
explicitly construct a new machine only after the cause has been addressed.
Temporary obstruction/planning failures defer a bay for a cooldown instead of
changing WP2's static geometry decision permanently.

## Adapter contract to agree with Rohan and the other owners

| Input/output | Contract |
| --- | --- |
| `Observation.pose`, bay targets and plans | rear-axle poses in one consistent metric frame; yaw in radians |
| `now`, `pose_stamp`, `map_stamp`, `safety_stamp` | seconds from the same monotonically advancing simulation clock |
| `speed` | measured signed forward speed in m/s, not requested speed |
| `safety_clear` | fresh externally computed clearance/obstacle result; do not hardcode `True` |
| `assessment_stamp` | stamp of the selected bay's actual reassessment, not merely a new map arrival; filled by `step_with_map` |
| `REQUEST_PLAN` | asynchronously request a complete manoeuvre to `target`; echo `request_id` and `bay_id` |
| `PlanResult.safe` | planner has checked the full vehicle sweep and current observations; final footprint acceptance alone is insufficient |
| `PlanResult.map_stamp` | stamp of the map used to check the plan, at least as new as the requested map |
| `PlanResult.plan` | non-null opaque planner/executor payload; its representation remains to be agreed |
| `ExecutionFeedback` | matching request ID and status `running`, `complete` or `failed` |
| `HOLD`, `FINISHED` | issue zero velocity and do not continue following an old path |
| `cancel_request_id` | cancel/ignore that pending planner request or active execution; delayed results must not restart it |
| `SEARCH` | permit the external exploration controller to request motion subject to its own live safety gate |
| `EXECUTE` | hand the checked plan to the external tracker; keep applying live obstacle checks every cycle |

The state machine emits intents, never velocity commands. Planner/executor side
effects must run once per request ID, rather than restarting the same trajectory
each time an `EXECUTE` intent is returned. Missing fresh sensor or safety input
produces `HOLD`. No fallback success is fabricated when a dependency is absent.

## Usage

```python
from parking_system.wp6_control import BayObserver, ParkingStateMachine, step_with_map

machine = ParkingStateMachine()
observer = BayObserver(vehicle, bay_assessment_config)
command = step_with_map(machine, observer, observation, obstacle_map, aisle_yaw)
```

The ROS adapter supplies `observation` from actual measurements and dispatches
`command` using the contract above. It must keep ticking during planning and
execution so that fresh safety observations can interrupt motion. Transition
records are available in `machine.events` with time, previous/new state, reason
and selected bay ID; consumers may persist them in the run log.

## Tests

From the repository root, with Python and NumPy installed:

```bash
python3 -m unittest discover -s tests -p 'test_wp6*.py' -v
python3 -m unittest discover -s tests -v
```

The tests cover rejected/pending bays, standstill and fresh reassessment, unsafe
or delayed plans, timeouts, obstacle interruption, data age, clock reset,
request correlation, final pose/heading and standstill verification. Adapter tests
include the real WP2 wrapper on a synthetic occupancy map. They do not constitute
a full autonomous parking run or validation of the unfinished external modules.

On Windows checkouts with automatic CRLF conversion, the existing WP1 exact-byte
world regeneration test can fail on line endings. Verify from a Linux checkout
with the repository's LF file content; do not regenerate or overwrite shared
worlds merely to compensate for a local checkout conversion.
