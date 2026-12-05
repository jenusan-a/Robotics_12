# Abdullah Alqadi — S3 reference trial correction

The updated trial code and metric helpers here come from [WP4 PR #5](https://github.com/jenusan-a/Robotics_12/pull/5) and the evening [S3 correction in PR #7](https://github.com/jenusan-a/Robotics_12/pull/7). That PR moves the S3 observation positions into the clear passage and reports 58/60 reference matches with WP2 and 50/60 with the footprint check. Both results are from the earlier synthetic-map experiment.

These files use the earlier WP1/WP2 layout and fixtures. To reproduce them, check out [the complete source commit](https://github.com/Aalqadi2005/Robotics_12/commit/66d1302), then use the commands below from that checkout. The assigned batch runner can be developed separately from these existing files.

## Reproduced offline results

The published source commit was rerun with 10 paired seeds per case.

| Method | Matched reference | Unsafe accepts | Missed |
| --- | ---: | ---: | ---: |
| Final footprint | 50/60 | 8 | 2 |
| Full WP2 assessment | 58/60 | 0 | 2 |

See the [summary table](offline-results/summary.csv) and [per-trial records](offline-results/trials.csv).
These measurements are from the WP2 synthetic reference-map comparison.

## Original WP4 commands

Run `python3 scripts/run_reference_trials.py --trials 10 --first-seed 0` from the repo root.
This compares the final-footprint check and WP2 assessment on the same synthetic occupancy map and
seeded observation poses for S1–S6. Both methods share the detector, including its early rejections.
The map comes from the lot geometry. The expected labels are design references, pending independent
manoeuvre validation. Each seed varies the observation position, not the map or sensor noise.

`results/reference/trials.csv` records each decision and reason. `summary.csv` counts correct decisions,
unsafe acceptances, unnecessary rejections, pending decisions and missed bays. For conditional error
rates, divide unsafe acceptances by reference rejects and unnecessary rejections by reference accepts.
Report detection coverage alongside those rates. The comparison covers WP2 through assessment only.

S3 samples the open passage 2 m to the right of the aisle centreline. With seeds 0–9, WP2
rejected eight S3 bays for insufficient turning room and missed two. The footprint check
accepted the same eight and missed the same two. Across all six bays, WP2 matched 58/60
reference decisions and the footprint check matched 50/60.

For integrated parking runs, record one CSV per attempt from manoeuvre start through stop, using
`time_s,x_m,y_m,yaw_rad,clearance_m,contact`. Use simulation time, the ground-truth rear-axle pose in
the goal frame, obstacle clearance for the robot body and 0/1 contact. Score each trace with
`python3 scripts/score_parking_trace.py --help` for the goal and required tolerances. Fix tolerances
before running trials. The scorer outputs collision, minimum clearance, final position and heading
error, elapsed time and success. Live collection requires a synchronised trace from the simulator.
