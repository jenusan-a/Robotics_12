# Near-boundary gap-width cases

Six cases test parking decisions close to the feasibility boundary. Each is a copy of S3
(`worlds/case_s3.sdf`) in which only the opening between the bay's two neighbours,
`car_S3_-1` and `car_S3_1`, and the robot start change. The bay, its goal pose
(x = -14.0, y = -14.6, 90°), every other car and the pedestrians stay as in S3.

## What the generator does

`parking_system/wp1_simulation/boundary_cases.py` (run as `scripts/generate_boundary_cases.py`):

- Places each neighbour at x = -14.0 ± (width/2 + 1.06), where 1.06 m is half the surveyed
  envelope width (`envelope_m` in `config/scene_ground_truth.json`). The opening is the
  distance between the two facing envelope edges.
- Narrows the target zone to x = -14.0 ± width/2, with S3's y range.
- Starts the robot west of the bay, facing east along the aisle: rear axle (-18.0, -10.475),
  model pose `[-17.0674, -10.475, 0.0]`. The start is checked clear of every obstacle and
  inside the south aisle.
- Writes `worlds/case_<id>.sdf` and appends one entry per case after S1–S6 in
  `config/parking_scenarios.json` and `config/scene_ground_truth.json`. Each world differs
  from S3 in three `<pose>` lines only, and re-running gives byte-identical files.

Each entry records `opening_width_m`, `required_width_m`, `width_margin_m`,
`entry_search_limit_m`, `entry_search_margin_m`, `threshold_region`, `variant_of: "S3"` and
`car_overrides`, the moved cars' positions. `scene_scenarios.case_bays` applies
`car_overrides`, so the validators and the evaluator check each case against its own cars.

`generate_world.py` rewrites both config files with S1–S6 only, so run the generator again
after it.

## Two thresholds

**Footprint threshold, 2.32 m.** The body width plus the parking clearance on both sides:
2.12 m (`config/limo.json`) + 2 × 0.10 m (`config/parking.json`). Every `expected` label
follows this threshold, so no label depends on a method under test. In this aisle every
opening at or above it can also be entered.

**Full-check entry-search limit, about 3.34 m.** The narrowest opening for which
`wp3_manoeuvre.reverse_entries` finds an entry: straight insertions of 0.7–1.75 m and a
quarter arc of radius 4.75–5.95 m, audited at 0.10 m clearance. This is a property of that
search, not of feasibility: narrower openings are still feasible with longer insertions.
`scripts/entry_limit_sweep.py` measures it on a noise-free 0.12 m grid: 3.34 m with the bay
as built and 3.32–3.48 m over sub-cell bay shifts. The cases use the band's centre, 3.40 m,
which lies on the same grid (2.32 m + 9 cells).

The same sweep shows the parked-footprint occupancy check alone first accepting at 2.46 m
as built (2.30–2.50 m over shifts), because obstacles are rasterised at cell centres.

| Region (`threshold_region`) | Width | Label |
|---|---|---|
| `infeasible` | < 2.32 m | REJECT |
| `feasible_below_entry_search_limit` | 2.32 m to 3.40 m | ACCEPT |
| `feasible_above_entry_search_limit` | ≥ 3.40 m | ACCEPT |

In the middle region a final-pose check should accept while the full check's search finds
no entry.

## Cases

| ID | Width (m) | vs 2.32 m | vs 3.40 m | `car_S3_-1` x | `car_S3_1` x | Region | Expected |
|---|---:|---:|---:|---:|---:|---|---|
| GW-2 | 2.08 | -0.24 | -1.32 | -16.10 | -11.90 | infeasible, narrower than the body | REJECT |
| GW-1 | 2.20 | -0.12 | -1.20 | -16.16 | -11.84 | infeasible, fits the body only | REJECT |
| GW+1 | 2.44 | +0.12 | -0.96 | -16.28 | -11.72 | feasible, below search limit | ACCEPT |
| GW+2 | 2.56 | +0.24 | -0.84 | -16.34 | -11.66 | feasible, below search limit | ACCEPT |
| GE-1 | 3.28 | +0.96 | -0.12 | -16.70 | -11.30 | feasible, below search limit | ACCEPT |
| GE+1 | 3.52 | +1.20 | +0.12 | -16.82 | -11.18 | feasible, above search limit | ACCEPT |

GW cases sit one and two map cells either side of 2.32 m; GE cases one cell either side of
3.40 m, outside the 3.32–3.48 m band. GW+1 is one cell above the footprint threshold, so the
occupancy check rejects it at some grid alignments, including the as-built one.

## Generate and check

Run from `parking_lot_sim/`:

```bash
python3 scripts/generate_boundary_cases.py          # write the six worlds and both configs
python3 scripts/generate_boundary_cases.py --check  # fail if any generated file is out of date
python3 scripts/validate_scenarios.py
python3 scripts/entry_limit_sweep.py                # needs NumPy, takes about two minutes
python3 -m unittest tests.test_boundary_cases
```

## Run and evaluate

Pass `--scenario` to the evaluator: all six cases share one bay and the run folder does not
record which world was launched. It then scores against that case's cars and target zone
and adds a `scenario_check` block comparing the outcome with `expected` (a match also needs
no chassis contact). Without `--scenario` the output is the same as for any other run.

| ID | Launch | Evaluate |
|---|---|---|
| GW-2 | `bash run_autonomous.sh scenario:=GW-2` | `python3 scripts/evaluate_run.py results/<run> --scenario GW-2` |
| GW-1 | `bash run_autonomous.sh scenario:=GW-1` | `python3 scripts/evaluate_run.py results/<run> --scenario GW-1` |
| GW+1 | `bash run_autonomous.sh scenario:=GW+1` | `python3 scripts/evaluate_run.py results/<run> --scenario GW+1` |
| GW+2 | `bash run_autonomous.sh scenario:=GW+2` | `python3 scripts/evaluate_run.py results/<run> --scenario GW+2` |
| GE-1 | `bash run_autonomous.sh scenario:=GE-1` | `python3 scripts/evaluate_run.py results/<run> --scenario GE-1` |
| GE+1 | `bash run_autonomous.sh scenario:=GE+1` | `python3 scripts/evaluate_run.py results/<run> --scenario GE+1` |

`bash run.sh GW+1` opens a case in Gazebo without the mission.

Results for these cases are in [BOUNDARY_RESULTS.md](BOUNDARY_RESULTS.md).

## Known limitations

- Moving the neighbours apart makes them overlap the next cars out, `car_south_filler_1`
  and `car_south_filler_2`, on the side away from the bay. The bodies overlap by up to
  about 0.5 m in the GE cases. All cars are static, so Gazebo applies no contact forces,
  but the overlap is visible.
- Scenario runs plan the entry with `analytical_parking` arcs and the Nav2 planner;
  `reverse_entries` runs only when a bay is confirmed during exploration. A live run's
  entry limit may therefore differ from 3.40 m. The labels do not
  change, because they follow the footprint threshold.
