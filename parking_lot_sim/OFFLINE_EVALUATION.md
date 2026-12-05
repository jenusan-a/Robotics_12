# Phase C: offline parking decisions (v0.7.4)

From this directory, with Python 3.11+, NumPy and Matplotlib:

```sh
python3 -m unittest discover -s tests -p 'test_offline_decisions.py' -v
python3 scripts/offline_decisions.py --trials 30 --seed 12074 --out offline_results
```

By default the harness reads the expanded v0.7.4 package in this branch.
Pass `--release /path/to/LIMO_Autonomous_Parking_v0.7.4.zip` to repeat the original
archive-based experiment. See [the original evaluation commit](https://github.com/Rohan-Harvey/IR_Group12/commit/fd060f613a9b0bfe07941491e7651aec8bb9cc72).
Outputs are the independent
`reference_labels.json`, per-decision `results.csv`, per-scene and pooled rates in
`summary.md`, and the `tradeoff.png` plot.

**Ground truth.** B1–B3 symmetrically widen the S3 opening. B4–B5 move only the
two S5 approach cars, leaving its pocket unchanged. The existing independent
labeller supplies the 0.10 m ground truth for every case and clearance arm.
B5's narrow entrance is certified with the labeller's closed-ring check using
surveyed envelopes and a clearance-expanded inscribed radius. Feasible cases
include a separate geometric witness; they do not have to be accepted by the
robot. S6 is static only: no pedestrian or wait behaviour is scored.

**Inputs.** Collision geometry and surveyed car envelopes are rasterised
at 0.12 m. Occupancy is sampled at cell centres; the release's grid check then
adds its usual half-cell-diagonal allowance. Zero noise is a single trial.
Low noise is ±0.06 m per position axis, ±1° yaw, ±1 cell per obstacle axis.
High noise is ±0.18 m, ±3°, ±2 cells. Translation shifts each obstacle's cells
as a block instead of introducing artificial holes. Yaw and position disturb
the fixed proposed goal; this is a proxy for pose estimation error, not a
localisation filter simulation. Scenes, noise draws and reference labels are
shared across decisions and the 0.10/0.20 m clearance settings.

**Methods.** Both get the same grid, proposed rear-axle pose, footprint, and
margin. The baseline uses the release's parked bounds and occupancy query.
The full check adds the unmodified v0.7.4 reverse-entry generator and its own
swept-path audit at the configured 4.75 m radius. Add a third callable to the
method dictionary to score it on the same inputs. The full check seeks entry
from a generated staging pose; it does not test travel from spawn to staging,
candidate discovery, SLAM, pedestrians, or closed-loop execution. Path finding
failure is a rejection by this method, not a proof of physical infeasibility.

**Reading the chart.** Lower left is better. Rates are unsafe accepts divided
by independently infeasible trials and unnecessary rejects divided by
independently feasible trials. These repeated, synthetic perturbations of a
fixed case set are not independent real-world observations; report them
separately from the live S1/S5 smoke tests.

**Why the feasible boundary cases were rejected.** The certified B1/B2 entries use longer straight insertions (2.25/2.75 m) than v0.7.4 searches (at most 1.75 m), while B4's witness uses a multi-point manoeuvre to reach staging followed by a 4.75 m straight reverse outside that entry template; the full-path check also uses a wider steered envelope, so the search limits are not isolated as the sole cause.
The reachability test certifies routes found by a separate offline lattice search that is not included in this repository.
