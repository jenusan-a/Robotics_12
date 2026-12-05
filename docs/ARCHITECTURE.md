# How the code is currently modularised

Phase 2 continues on `jenusan/fix-issue1-stalls`, starting at `950f1ac`.
Implementation lives in `parking_lot_sim/parking_system/`. The scripts in
`parking_lot_sim/scripts/` call the package entry points.

## 1. The big picture

```mermaid
flowchart LR
    subgraph ROSFREE["Work packages (pure Python, no ROS)"]
        WP1["WP1 Simulation<br/>Abdullah"]
        WP2["WP2 Space assessment<br/>Jenusan"]
        WP3["WP3 Manoeuvre<br/>Rohan"]
        WP4["WP4 Evaluation<br/>Abdirahman"]
        WP5["WP5 Mapping and localisation<br/>Yu Chang"]
        WP6["WP6 Control<br/>Yikun"]
    end
    COMMON["common<br/>geometry, footprint + survey blockage expiry"]
    INT["integration (team-owned)<br/>ROS nodes + wiring"]

    WP1 --> COMMON
    WP2 --> COMMON
    WP3 --> COMMON
    WP5 --> COMMON
    WP6 --> COMMON
    WP4 --> COMMON
    WP4 -.->|"ground truth, evaluation only"| WP1
    INT --> WP2
    INT --> WP3
    INT --> WP5
    INT --> WP6
    INT --> COMMON
```

Three layers:

| Layer | Rule | Who owns it |
| --- | --- | --- |
| `common/` | Shared geometry, footprint and survey blockage expiry. Imports no WP. | Everyone |
| `wpN_*/` | One folder per work package. **No ROS imports. No imports of other WPs.** | The WP owner |
| `integration/` | The only place that talks to ROS and the only place that combines WPs. | The team, jointly |

## 2. What is in each package

| Package | Owner | Files (lines) | Main contents |
| --- | --- | --- | --- |
| `common` | all | `geometry.py`, `vehicle.py`, `survey.py` | Shared geometry, vehicle footprint, and survey blockage expiry |
| `wp1_simulation` | Abdullah | `generate_world.py` (518), `scene_robot.py` (346), `scene_people.py` (227), `scene_scenarios.py` (233), `validate_world.py` (250), `validate_scenarios.py` (183), `scene_geometry.py` (22) | World/robot/pedestrian generation, the six S1–S6 cases, scene validators |
| `wp2_space_assessment` | Jenusan | `bay_assessor.py`, `candidates.py`, `assessment.py` | `BayAssessor` owns bay discovery, standstill confirmation, wall alignment and requalification |
| `wp3_manoeuvre` | Rohan | `planner.py`, `reverse_parking.py`, `swept_path.py`, `recovery.py`, `navigation_config.py` | `ManoeuvrePlanner` owns staging, rejection and recovery history, and checks returned paths against map and motion evidence |
| `wp4_evaluation` | Abdirahman | `evaluate_run.py` (326), `evaluate_parking_pose.py` (70) | Scores a finished run against simulator ground truth |
| `wp5_mapping` | Yu Chang | `world_model.py`, `occupancy.py`, `localization.py`, `exploration.py`, `map_grid.py` | `WorldModel` owns scan evidence, SLAM fusion, snapshots, localisation and survey-goal selection |
| `wp6_control` | Yikun | `state_machine.py`, `guard.py`, `tracking.py`, `safety.py` | `Supervisor` and `PathFollower` handle mission actions, tracking, parking holds and verification. `MotionHistory` checks recurring motion. `GuardPolicy` authorises the final command |
| `integration` | team | `mission.py`, `guard.py`, `opening_observer.py`, `diagnose_navigation.py`, `map_support.py`, `ros_io.py`, `mission_display.py`, `run_evidence.py` | ROS nodes and conversions, publisher wiring, Nav2 calls, RViz messages and run artefacts |

## 3. Runtime: the ROS nodes and the data flow

`launch/autonomous_parking.launch.py` starts Gazebo, SLAM Toolbox, the Nav2 planner and these project nodes, all
built from `integration/`:

```mermaid
flowchart LR
    GZ["Gazebo<br/>/scan, /scan_low_front, /scan_low_rear,<br/>/odom, /imu, /joint_states"]
    SLAM["SLAM Toolbox<br/>/map"]
    NAV2["Nav2 planner<br/>SmacHybrid, Reeds-Shepp"]
    MS["map_support<br/>padded Nav2 map"]
    MISSION["mission.py<br/>ROS I/O + WP2/3/5/6 wiring"]
    OBS["opening_observer<br/>RViz/log measurements"]
    GUARD["guard.py<br/>final speed authority"]
    EVAL["WP4 evaluate_run<br/>after the run"]

    GZ --> SLAM --> MS --> NAV2
    GZ --> MISSION
    SLAM --> MISSION
    MISSION -->|"plan request"| NAV2 -->|"path"| MISSION
    MISSION -->|"/parking/planning_map"| OBS
    OBS -->|"/parking/opening_measurements"| MISSION
    MISSION -->|"/parking/requested_cmd"| GUARD
    GZ --> GUARD
    GUARD -->|"/cmd_vel"| GZ
    GUARD -->|"/parking/guard"| MISSION
    MISSION -->|"result.json, decisions.jsonl, run.csv"| EVAL
```

- **mission.py** coordinates sensor evidence, bay assessment, path planning
  and the WP6 supervisor. It resolves TF, schedules work, submits and
  cancels Nav2 requests, and dispatches the supervisor's actions. It
  publishes the existing phase labels and requested commands.
- **guard.py** reads lidar and odometry and publishes the command
  authorised by WP6's `GuardPolicy` to `/cmd_vel`.
- **mission_display.py** publishes paths, maps and RViz inspection markers.
  **run_evidence.py** writes telemetry, decision logs, maps and the final result.
- **Ground truth** is only read by WP4 (and validators/tests), never by anything that drives.

## 4. How independence is enforced

`tests/test_architecture.py` parses every import with `ast` and fails if:

1. a WP imports anything except `common` and itself (the only exception: WP4 may import WP1 for ground truth);
2. `common` imports a WP;
3. `common` or any WP imports ROS (`rclpy`, `tf2_ros`, `launch*`, `*_msgs`, …);
4. the checks would pass vacuously (it checks that known imports are still seen).

Where one WP genuinely needs another WP's logic, **integration passes it in as a function argument** instead of an
import:

| Call site (integration) | Callee (WP) | Injected function |
| --- | --- | --- |
| `mission.py` → `analytical_parking(..., score_bay=slot_score)` | WP3 | WP2 `slot_score` |
| `mission.py` → `local_survey_path(..., audit=audit_path)` | WP5 | WP3 `audit_path` |
| `opening_observer.py` → `measure_opening(..., audit=audit_path)` | WP2 | WP3 `audit_path` |

So each WP can be tested on its own with a stub, and the coupling is visible in one place.

## 5. Phase 2 integration boundary

WP2, WP3, WP5 and WP6 own their local decisions and state. Mission still
coordinates the cross-package sequence, including candidate selection,
Nav2 retries, survey recovery, final bay requalification and command
publishing. This keeps callbacks across work packages visible at the
composition point. The architecture tests enforce that the work packages
remain ROS-free and independent.
