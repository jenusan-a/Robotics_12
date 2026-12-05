# Parking robot and scenes (WP1)

ROS 2 Jazzy · Gazebo Harmonic · AgileX LIMO (Ackermann steering, 360° lidar, two near-ground lidars, odometry, contact sensor)

## Setup

Enter the ROS environment:
`toolbox enter jazzy && cd ~/Downloads/IR_Group12_Fallback && source /opt/ros/jazzy/setup.bash`

## Run

Open the simulation:
`bash run_sim.sh`

Open with RViz:
`bash run_sim.sh rviz:=true`

Run headless:
`bash run_sim.sh gui:=false`

Start the robot just before a test bay (s1–s6):
`bash run_sim.sh case:=s3`

Start the robot elsewhere (x, y, yaw in degrees):
`bash run_sim.sh start:=-20,-6.65,0`

Drive a test curve (with the simulation open):
`python3 scripts/check_sim.py`

Rebuild the world after editing `config/lot_design.json`:
`python3 scripts/generate_parking_lot.py`

## Check

Offline tests:
`python3 -m pytest tests -q`

Full simulation check:
`bash scripts/smoke_test.sh`

Full simulation check from a test bay:
`bash scripts/smoke_test.sh case:=s3`

Black Gazebo window:
`export LIBGL_ALWAYS_SOFTWARE=1`

## Test bays

| Bay | Test | Expected |
| --- | --- | --- |
| S1 | 2.6 m gap | REJECT |
| S2 | 2.8 m gap | ACCEPT |
| S3 | Aisle obstacle leaves 3.0 m in front of the bay | REJECT |
| S4 | Neighbour protrudes 1.5 m | ACCEPT |
| S5 | Neighbours angled 20° inward | REJECT |
| S6 | Neighbours staggered +0.7 m / −0.4 m | ACCEPT |
