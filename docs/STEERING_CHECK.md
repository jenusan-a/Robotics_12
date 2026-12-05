# Steering check

The proposal feedback asked that the manoeuvre planner genuinely respects the car's steering limit and non-holonomic motion: a path that is geometrically clear is not necessarily one the vehicle can drive. This check measures, from recorded runs, how hard the car actually steered and how tight it actually turned.

## Tool

`parking_lot_sim/scripts/steering_check.py` reads `run.csv` from each run folder.

| Measure | How it is computed |
| --- | --- |
| Max steering | The two front-wheel angles are converted to the equivalent single (bicycle) steering angle, cot(d) = (cot(d_left) + cot(d_right)) / 2. The inner wheel always turns further than this, so its angle alone overstates the steering |
| Samples over limit | Samples whose equivalent angle exceeds `steering_limit_rad` in `config/limo.json` (0.45 rad) |
| Min driven radius | Odometry speed divided by yaw rate, while the car moves at 0.2 m/s or more and turns at 0.02 rad/s or more |
| Turning samples below min radius | Samples tighter than wheelbase / tan(steering limit) = 3.86 m |

Planned manoeuvres use a 4.75 m radius (`planning_radius_m` in `config/parking.json`), which leaves room between the plan and what the car can physically do.

```bash
cd parking_lot_sim
python3 scripts/steering_check.py results/<run 1> results/<run 2> ... --phases --json ../docs/steering_check.json
```

`--phases` breaks each run down by mission phase, so parking manoeuvres can be checked separately from survey driving.

## Results

To be filled in from runs on `main`: paste the table, and state the largest steering angle, the tightest driven radius overall and during parking, and whether any sample exceeded the limits.
