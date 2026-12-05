# Live Gazebo results for v0.7.4

- [live_runs.csv](live_runs.csv) records individual runs and their evidence. It contains 20 logged runs on the `4454b7d` simulator baseline and a separate PR #8 run excluded from the totals.
- [live_summary.md](live_summary.md) gives the scenario totals, failure reasons and evidence caveats. Overview and S1 are scored by whether the robot parked. S5 is scored by whether it avoided the S5 bay.
- [live_success.png](live_success.png) plots those results in greyscale at single-column width.

The evidence combines Abdulrahman Hirsi’s VM runs, Yikun Yang’s logged runs L1–L4 plus the additional 14:16 run reported on 5 December, and Abdullah Alqadi’s six batch runs. Yikun’s unlogged M1–M4 are excluded from the totals. [Abdullah’s PR #14](https://github.com/jenusan-a/Robotics_12/pull/14)

The CSV keeps Gazebo ground-truth pose errors and the robot’s self-estimated pose errors in separate columns. Unconfirmed fields are marked, and blank pose-error cells indicate that a value was unavailable.
