# SLAM-Based Autonomous Parking for a Mobile Robot in Unmarked Environments

Intelligent Robotics Group 12 proposal. Text copy of `one_page_proposal.pdf` (same folder) for
searching and referencing; the PDF is the original.

## 1. Research question and contribution

We propose a SLAM-based mobile robot system for reverse perpendicular parking in an initially
unknown, unmarked environment. Angled vehicles can leave gaps that appear large enough to park in
but lack sufficient interior or turning space. We will develop a parking-space assessment that
combines observed free-space geometry, final robot placement and manoeuvre feasibility. Our
research question is whether checking both the final parking position and the reverse-entry path
leads to more reliable parking-space decisions than checking the final position alone. Controlled
changes in vehicle angle, gap dimensions and approach clearance will make this contribution
testable.

## 2. Robotic system and overall architecture

We will use an existing simulated car-like robot with ROS 2, LiDAR, wheel odometry and
forward/reverse steering control. Our modular architecture will pass sensor data to SLAM for pose
estimation and occupancy mapping [1]. The map and pose will feed a parking-space evaluator that
generates target poses from free space and local aisle geometry. Its output will feed a manoeuvre
planner that checks the robot footprint, safety margins, steering limits and swept path; a
tracking controller will convert the planned trajectory into speed and steering commands. A
supervisory state machine will coordinate observation, target selection, parking and stopping,
with live obstacle checks able to interrupt motion. Unobserved space will require additional
sensing. LiDAR-based perpendicular-parking research [2] supports the sensing and manoeuvring
approach. We will implement a taught localisation or mapping algorithm. Navigation will use
sensor-derived estimates; simulator ground truth will be reserved for independent evaluation.

**LiDAR and odometry → SLAM map and pose → Space assessment → Manoeuvre planner → Tracking and stop control**

## 3. Minimum viable product and extension

Our MVP will map a static parking area, assess unmarked spaces, execute reverse perpendicular
parking and reject unsuitable spaces. Tests will include aligned vehicles, inward-angled vehicles,
protruding corners and restricted turning room. After the MVP, we will explore a crossing obstacle
or a newly occupied target as an optional extension, testing stopping, reassessment and target
reselection.

## 4. Evaluation

We will compare our assessment with a final-placement-only baseline using matched maps, scenes and
starting conditions across repeated trials. Independent geometry and motion checks will establish
feasible and infeasible reference cases. Measures will include unsafe acceptance, unnecessary
rejection, parking completion, contacts, minimum clearance, final pose error and manoeuvre time.
Success tolerances and margins will be fixed before testing; unsafe baseline cases will be assessed
offline or independently stopped.

## 5. Plan, main risk and fallback

**First steps.** Validate sensors, SLAM and reversing; agree map, pose and trajectory interfaces;
integrate assessment and control; then run comparative trials. Track code, configurations and
results in Git.

**Main risk.** Pose/map errors near occluded gaps and unreliable reverse tracking can undermine
clearance checks. Test these interfaces early, inspect estimation errors and enforce stopping
margins.

**Fallback.** Use simpler static layouts, wider gaps and shorter approaches while retaining
sensor-based SLAM, the implemented classroom algorithm and the manoeuvre-feasibility comparison.
Defer dynamic extensions until the static system is reliable.

## 6. Planned member contributions

| Member | Contribution |
| --- | --- |
| Abdullah Alqadi | Configure robot sensors and control interfaces; write parameterised scene-generation scripts and verify simulation launches. |
| Jenusan Ayathurai | Implement candidate target-pose generation and footprint/clearance assessment, including accept/reject decisions and tests for irregular gaps. |
| Rohan Harvey | Implement reverse manoeuvre planning and swept-path collision checks; test steering limits and restricted approaches. |
| Abdirahman Hirsi | Write repeatable trial and metric-logging scripts; construct reference cases and calculate comparison results. |
| Yu Chang | Implement the localisation or mapping algorithm, including its estimation logic; write module tests and quantify pose or map error. |
| Yikun Yang | Implement trajectory tracking, motion-state transitions and obstacle-triggered stopping; test reverse execution and recovery. |

We will agree interfaces, integrate components, discuss results and write the report together, with
individual contributions documented in the development record.

## References

1. H. Durrant-Whyte and T. Bailey, "Simultaneous localization and mapping: Part I," *IEEE Robotics
   & Automation Magazine*, 13(2), 99–110, 2006. doi:10.1109/MRA.2006.1638022
2. T. Gamberov et al., "Autonomous Perpendicular Parking of a Car-Like Robot in an Unknown
   Environment," *Advances in Transdisciplinary Engineering*, 2024. doi:10.3233/ATDE240681
