# Near-boundary gap-width results

The six gap-width cases ([BOUNDARY_CASES.md](BOUNDARY_CASES.md)) test both parking checks
right at the edge of what the car can fit into. Checking the full reverse manoeuvre never
accepted a gap the car cannot enter, but it rejected most gaps the car can enter: every
feasible width below 3.34 m offline, and every feasible target bay in the live runs. The cause
is the entry search, not true feasibility.

## Summary

| Measure | Final pose only | Full check (final pose + reverse path) |
|---|---|---|
| First accepted width, bay as built (true limit 2.32 m) | 2.46 m | 3.34 m |
| First accepted width over 12 sub-cell bay shifts | 2.30–2.50 m | 3.32–3.48 m |
| Agrees with the true label, 81 widths 2.00–3.60 m | 74 / 81 | 30 / 81 |
| Infeasible widths accepted (16 widths below 2.32 m), as built | 0 | 0 |
| Feasible widths rejected (65 widths from 2.32 m), as built | 7 (2.32–2.44 m) | 51 (2.32–3.32 m) |
| Live target-bay verdicts in the four feasible cases | accept, 8 of 8 | reject, 8 of 8 |
| Live cases passed (six cases, one run each) | – | 2 of 6, both REJECT cases |
| Chassis contacts, live | – | 0 |

## Offline sweep

`scripts/entry_limit_sweep.py --shifts 12` places S3's two neighbours at every opening width from
2.00 to 3.60 m in 0.02 m steps, on a noise-free 0.12 m grid where every cell is observed. For each
width it runs the final-pose occupancy check (`final_only`) and the full check, which adds a
`wp3_manoeuvre.reverse_entries` path (`full_path`). Settings: clearance 0.10 m, turning radius
4.75 m, bay at x = -14.0.

First accepted width at each sub-cell bay shift:

| Bay shift (m) | Final pose only (m) | Full check (m) |
|---:|---:|---:|
| 0.00 (as built) | 2.46 | 3.34 |
| 0.01 | 2.44 | 3.36 |
| 0.02 | 2.42 | 3.36 |
| 0.03 | 2.44 | 3.34 |
| 0.04 | 2.46 | 3.32 |
| 0.05 | 2.48 | 3.44 |
| 0.06 | 2.50 | 3.46 |
| 0.07 | 2.32 | 3.48 |
| 0.08 | 2.30 | 3.48 |
| 0.09 | 2.32 | 3.46 |
| 0.10 | 2.50 | 3.44 |
| 0.11 | 2.48 | 3.42 |

Both checks accept every wider width once they first accept (monotonic at every shift).

- The final-pose check first accepts between 0.02 m below and 0.18 m above the true limit. At the
  0.08 m shift it accepts 2.30 m, one step below 2.32 m, so it can also accept an infeasible
  gap. This comes from rasterising obstacles at cell centres.
- The full check never accepts below 3.32 m. Between 2.32 m and its first accepted width the
  gap is feasible, but the search's straight insertions of 0.7–1.75 m and quarter arcs of
  radius 4.75–5.95 m find no entry. The swept body is 2.56 m wide while steering, plus 0.10 m
  clearance on each side.

## Reference labels

`scripts/reference_labels.py` labels each case from the world geometry alone, without either
method under test.

| Case | Opening (m) | Margin vs 2.32 m | Label | Reason |
|---|---:|---:|---|---|
| GW-2 | 2.08 | -0.24 | INFEASIBLE | `blocked_final_pose` |
| GW-1 | 2.20 | -0.12 | INFEASIBLE | `blocked_final_pose` |
| GW+1 | 2.44 | +0.12 | FEASIBLE | `reverse_entry_witness` |
| GW+2 | 2.56 | +0.24 | FEASIBLE | `reverse_entry_witness` |
| GE-1 | 3.28 | +0.96 | FEASIBLE | `reverse_entry_witness` |
| GE+1 | 3.52 | +1.20 | FEASIBLE | `reverse_entry_witness` |

## Live runs

One headless run per case with `scripts/run_batch.py`, scored by `scripts/evaluate_run.py
--scenario <case>`. The verdict columns count the `comparison` events in `decisions.jsonl` whose
goal is the target bay. Each event records `final_pose_only` and the full check's `swept_path`
outcome.

| Case | Opening (m) | Expected | Final pose (target bay) | Full check (target bay) | Full-check reason | Outcome | Verdict |
|---|---:|---|---|---|---|---|---|
| GW-2 | 2.08 | REJECT | not logged | not logged | – | parked in another bay (S6 zone) | pass |
| GW-1 | 2.20 | REJECT | not logged | not logged | – | mission timeout (650 s) | pass |
| GW+1 | 2.44 | ACCEPT | accept (1) | reject (1) | `planner_result_208` ×1 | mission timeout | fail |
| GW+2 | 2.56 | ACCEPT | accept (1) | reject (1) | `planner_result_208` ×1 | mission timeout | fail |
| GE-1 | 3.28 | ACCEPT | accept (4) | reject (4) | `occupied_sweep` ×3, `no_final_reverse_approach` ×1 | parked in another bay (S6 zone) | fail |
| GE+1 | 3.52 | ACCEPT | accept (2) | reject (2) | `occupied_sweep` ×1, `no_final_reverse_approach` ×1 | mission timeout | fail |

`planner_result_208` is Nav2's `NO_VALID_PATH`. In GW-2 and GW-1 the target bay was dropped before
the path check, and that rejection is not logged, so neither verdict is recorded. Both still pass
because the robot did not park in the target bay.

GE+1 (3.52 m) is accepted offline but rejected live. The live map is built from scans, so car
edges come out noisier and wider than the exact offline geometry, and 3.52 m is only 0.04–0.20 m
above the offline limit.

## Limitations

- One live run per case, not repeated trials. The offline sweep is the stronger evidence.
- Narrow-case rejections before the path check are not logged, so the live comparison only covers
  bays that reached the planner.
- The offline grid is noise-free and fully observed. It shows the methods' geometric limits, not
  live map error.

## Reproduce

From `parking_lot_sim/` (the sweep needs NumPy):

```bash
python3 -B scripts/entry_limit_sweep.py --start 2.00 --stop 3.60 --step 0.02 --shifts 12
python3 -B scripts/reference_labels.py --format markdown
python3 scripts/run_batch.py --scenarios GW-2 GW-1 GW+1 GW+2 GE-1 GE+1
```

The batch writes `summary.csv` and, per run, `evaluation.json` and `mission/<time>/decisions.jsonl`.
