# LIMO model resources (third-party, Apache-2.0)

`meshes/limo_base_medium.dae` and `meshes/limo_wheel_medium.dae` are reduced versions of the body and wheel
meshes from the [AgileX LIMO ROS 2 repository](https://github.com/agilexrobotics/limo_ros2) (Humble branch,
`limo_car` package, Apache License 2.0, see `LICENSE.apache-2.0`).

Provenance in this project: copied unchanged from our earlier group repo `Rohan-Harvey/IR_Group12`,
`LIMO_Autonomous_Parking_v0.7.4.zip` (uploaded by Yu Chang, commit `b94985b`). See `docs/REUSE.md`.

Changes made by this project (as required by Apache-2.0 section 4):
- The meshes are used only as visuals. They are scaled uniformly (about 7.8x) so the robot is car-sized
  (2.12 m wide) by `ir_parking/wp1_simulation/robot_model.py`.
- Collision shapes, sensors and the drive plugin are our own SDF, not the upstream xacro.
