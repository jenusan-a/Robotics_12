# Design decisions

| Decision | Why | Alternative | Owner | Date |
| --- | --- | --- | --- | --- |
| Log-odds occupancy grid mapping | Lecture S5 method, where each scan is a simple addition per cell. | Counting hits only, rejected because it has no probabilistic meaning. | Abdul | 2026-12-04 |
| 5 cm grid cells | Matches Jen's lot_map and the 5 cm steps in ObstacleMap.ray and classify. | 10 cm cells, rejected because S2 has only 14 cm of width to spare. | Abdul | 2026-12-04 |
| One hit makes a cell occupied, three misses make it free | Lidar noise is far below a cell, but one grazing beam should not erase a car edge. | Equal hit and miss weights, rejected because one passing beam could clear an edge. | Abdul | 2026-12-04 |
| Log-odds clamped to [-2, 3.5] | A cell can still change state within about 12 scans if something moves. | No clamp, rejected because long-observed cells would never update. | Abdul | 2026-12-04 |
| No-return readings add free space up to 10 m and no endpoint | No return proves the beam hit nothing, but far cells suffer most from heading error. | Ignoring no-return beams, rejected because open aisle would stay unknown. | Abdul | 2026-12-04 |
| Keep hit and miss counts per cell | Gives per-cell evidence for the map uncertainty the lecturer asked for. | Log-odds only, rejected because it cannot tell few readings from many conflicting ones. | Abdul | 2026-12-04 |
| Each cell updated at most once per scan | Follows the textbook algorithm, so cells near the sensor are not over-counted. | One update per beam, rejected because near cells get dozens of updates per scan. | Abdul | 2026-12-04 |
| Map with known poses first | Separates mapping error from localisation error. | Starting with SLAM, rejected because errors could not be attributed. | Abdul | 2026-12-04 |
| Simulated lidar sees only objects taller than its plane | Matches how the Gazebo lidar scans one horizontal plane. | Mapping every box, rejected because it hides the S3 blind spot. | Abdul | 2026-12-04 |
| S2 compared from detection pose x = -4 m | Both maps find S2 there, and the script prints the other poses too. | x = -2 m, rejected because the S3 obstacle breaks row_line on the ideal map. | Abdul | 2026-12-04 |
| One world per test case, built by Jen's generator with only that case | One case's obstacle can no longer affect another case's detection. | Keeping all six cases in one lot, rejected because the S3 obstacle hid S2 from the detector. | Abdul (for Jen) | 2026-12-04 |
| Other bays in a case world hold ordinary parked cars | Jen's row_line needs car hits along 30% of its 20 m scan. | Only the case's two neighbour cars, rejected because row_line would find no row. | Abdul (for Jen) | 2026-12-04 |
| Case worlds generated on demand into git-ignored worlds/cases/ | Six generated worlds would add about 1.7 MB to the repo. | Committing them, rejected to keep the repo small. | Abdul | 2026-12-04 |
| Case worlds built by a new script, not an option in generate_parking_lot.py | Leaves Jen's code untouched. | Extending Jen's script, rejected because it changes another owner's file. | Abdul | 2026-12-04 |
| Simulated drive starts at the case spawn, detection 4 m further on | The same setup for every case, matching the earlier S2 pose. | Hand-picked poses per case, rejected because that would tune the result. | Abdul | 2026-12-04 |
| S3 drive uses the middle of the lane beside the aisle obstacle | The spawn line runs through the obstacle, and keeping to the lane centre is the usual rule. | Driving the spawn line, rejected because the robot would hit the obstacle. | Abdul | 2026-12-04 |
| Low front and rear lidars added at their URDF mounts | The 1.0 m S3 obstacle is below the main lidar plane at about 1.18 m. | Main lidar only, rejected because the aisle obstacle stays invisible. | Abdul | 2026-12-04 |
| One grid layer per lidar height inside the same mapper | In one shared grid the main lidar passed over the obstacle and turned the low lidars' 88 into 12 (free). | One shared grid as first planned, rejected because the obstacle disappeared again. | Abdul | 2026-12-04 |
| Layers combined: most occupied layer if any leans occupied, else most free layer | An obstacle seen at either height wins, but a weak low-layer reading cannot override a confident free main layer. | Plain maximum, rejected because it left uncertain arcs at the low lidars' 6 m range. | Abdul | 2026-12-04 |
| Low layer kept in my mapper, not passed as Jen's optional ObstacleMap low layer | Keeps Jen's export format and needs no change to her code. | Jen's low layer, rejected for now because its lookup interface is not defined yet. | Abdul | 2026-12-04 |
| Offline drive scans all three lidars at each 10 Hz pose | Keeps the known-pose demo simple. | Separate 12 Hz timing for the low lidars, not needed when poses are known. | Abdul | 2026-12-04 |
