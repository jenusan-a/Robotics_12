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

Two single-pass runs on `main`, both of which inspected all five test regions and parked in region 5.

| Run | Phase | Max steering (rad) | Samples over limit | Min driven radius (m) | Turning samples below 3.86 m |
|---|---|---|---|---|---|
| Run 1 | all | 0.405 | 0/919 | 4.27 | 0/370 |
| Run 1 | survey driving | 0.405 | 0/662 | 4.27 | 0/258 |
| Run 1 | inspection probe | 0.403 | 0/39 | 4.29 | 0/31 |
| Run 1 | parking manoeuvre | 0.338 | 0/102 | 5.24 | 0/81 |
| Run 2 | all | 0.410 | 0/949 | 4.23 | 0/341 |
| Run 2 | survey driving | 0.406 | 0/703 | 4.26 | 0/237 |
| Run 2 | inspection probe | 0.410 | 0/46 | 4.23 | 0/27 |
| Run 2 | parking manoeuvre | 0.366 | 0/112 | 4.78 | 0/77 |

The car never steered past its 0.45 rad limit: the largest equivalent steering angle was 0.41 rad, and none of the 1,868 samples went over. The tightest turn it actually drove was 4.23 m, above the 3.86 m minimum the limit allows. During the parking manoeuvres themselves it never turned tighter than 4.78 m or steered more than 0.37 rad, which matches the 4.75 m radius the planner uses. So the planned manoeuvres are ones the car can physically drive, with some margin left between the plan and the vehicle's limit.

The full per-run data is in `docs/steering_check.json`.
