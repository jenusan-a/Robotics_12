# Abdullah’s parking simulation contributions

The [v0.7.4 batch runner](https://github.com/jenusan-a/Robotics_12/pull/9) ran the overview and S1 scenarios headlessly with a 900-second limit per case. In [six Gazebo trials](live-runs/baseline.csv), overview parked three times and S1 reached the mission timeout three times. Elapsed times are wall-clock seconds on one machine. The simulator used baseline 4454b7d with runner a88b7ac.

## Earlier simulation work

These standalone experiments use their original scene geometry. Run the commands below from the indicated folder with Python 3 and NumPy installed.

- In `robot-and-scenes`, run `PYTHONPATH=ir_parking python3 -m ir_parking.wp1_simulation.generate_scene --scenario e1_clear_bay --output-dir /tmp/e1-parking`. The generator includes the robot model, six proposal scenarios, five boundary cases and seeded starting positions. Run `PYTHONPATH=ir_parking python3 -m unittest discover -s tests`. [Original source and commit history](https://github.com/adothirsi/IR_Group12_Parking/commits/abdullah/robot-and-scenes)
- In `fully-occupied`, run `python3 scripts/generate_parking_lot.py --fully-occupied` and `python3 -m unittest discover -s tests`. The original WP1 generator and its fixtures are included to reproduce the 68-car world. To inspect the generated scene in Gazebo Harmonic, run `GZ_SIM_RESOURCE_PATH="$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}" gz sim worlds/fully_occupied.sdf`. The offline checks measure gaps between parked cars and verify that the driving aisles stay clear. [Original fully occupied lot PR](https://github.com/jenusan-a/Robotics_12/pull/6)
- The [scenario guide](https://github.com/jenusan-a/Robotics_12/pull/3), [paired trial scripts](https://github.com/jenusan-a/Robotics_12/pull/5) and [S3 correction](https://github.com/jenusan-a/Robotics_12/pull/7) document the earlier scenarios and evaluation work.
