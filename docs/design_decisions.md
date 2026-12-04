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
