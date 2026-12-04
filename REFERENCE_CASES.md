# v0.7.4 reference case geometry

**Opening margin = available opening width − required width.** Available
width is the shortest distance between opposing obstacle edges, measured
perpendicular to the bay axis over the length occupied by the parked footprint.
Required width is the 2.12 m body width from `config/limo.json` plus twice the
0.10 m parking clearance from `config/parking.json`, giving 2.32 m. A positive
value means the opening is wide enough. A negative value means it is too narrow.

Source revision `b94985b`, release ZIP `LIMO_Autonomous_Parking_v0.7.4.zip`.
Generate the table with `python3 -B scripts/reference_labels.py --format markdown`
from the simulator directory in the checkout. The script reads the release
worlds and configurations. Left and right are relative to the parked heading.
Car edges use the surveyed car envelopes at their world model poses.

**S2 and S4:** The opening margins are descriptive. The deciding constraint
is that the required final footprint overlaps a car in both cases.

| Case | Available width (m) | Required width (m) | Opening margin (m) | Limiting models (left / right) |
| --- | ---: | ---: | ---: | --- |
| S1 | 6.280 | 2.320 | +3.960 | `car_S2_1` / `car_S2_-1` |
| S2 | 1.054 | 2.320 | -1.266 | `car_S1_right` / `car_S1_left` |
| S3 | 1.700 | 2.320 | -0.620 | `car_S3_-1` / `car_S3_1` |
| S4 | 3.296 | 2.320 | +0.976 | `car_S4_-1` / `car_S4_1` |
| S5 | 3.400 | 2.320 | +1.080 | `car_S5_side_-1` / `car_S5_side_1` |
| S6 | 8.000 | 2.320 | +5.680 | `car_S6_1` / `car_S6_-1` |

The previous fixed-pose values in metres were S1 +1.021, S2 −0.533, S3 −0.210, S4 −0.378, S5 +0.640, S6 +0.297. They measured
separation or penetration between the footprint at a fixed pose and a nearest car. This
column measures the narrowest cross-section bounded by both sides of the bay
and subtracts the padded body width. Both limiting model names are shown.

- S2 narrows within the parked length. The two angled cars bound the same minimum-width cross-section.
- S4 has enough cross-bay width. The supplied 55° diagonal exceeds the 10° allowance by 25°.
- S5 has enough width in the final pocket. The separate 1.75 m approach throat prevents entry.
- S6 is wide enough in static geometry. Pedestrian timing still affects entry.

## Near-boundary variants to generate

- Parallel opening with centred perpendicular pose at 2.07, 2.12 and 2.17 m
  to bracket physical contact, then 2.20, 2.32 and 2.44 m to bracket the
  benchmark's padded final footprint at roughly one 0.12 m planning cell.
- S2 rear taper with the mouth fixed. Rotate or translate the inner cars
  until the perpendicular fixed pose has −0.12, 0 and +0.12 m opening margin.
- S4 diagonal neighbours tuned so the first collision-free heading is
  8°, 10° or 12° off perpendicular. Sweep heading to locate that first pose.
- S5 approach throat variants at 2.74, 2.86 and 2.98 m, bracketing the
  steered width plus 0.30 m padding. Keep the final pocket fixed and audit
  the entire entry at each width.
- S6 hold the static layout fixed and vary pedestrian crossing phase near
  the first overlap with the planned swept footprint. Pair each run with
  a pedestrian-disabled control.
