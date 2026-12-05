# Adapted from our earlier group repo Rohan-Harvey/IR_Group12, parking_lot_sim/scripts/scene_robot.py
# (functions add_robot, sdf_mesh, sub, inertia and the dimension constants;
# LIMO_Autonomous_Parking_v0.7.4.zip, uploaded by Yu Chang, commit b94985b). See docs/REUSE.md.
# Copyright (c) 2026 parking_lot_sim contributors. MIT License, full text in LICENSE.parking_lot_sim.MIT.
# Changes:
#   - sensors trimmed to ONE 360-beam 10 Hz lidar plus the chassis contact sensor
#     (removed the 720-beam setting, two near-ground lidars, RGB camera, IMU, joint-state publisher);
#   - lidar range 20 m (was 30 m);
#   - ground-truth pose publisher moved to /robot/ground_truth_odom (bridged to /evaluation/* only);
#   - lidar max_angle set one beam short of +pi so the -pi/+pi beam is not duplicated (1 degree steps);
#   - the whole-scene scale factor was removed (it was always 1.0);
#   - spawn pose is an argument; URDF writer and metadata helper removed; geometry_from_rear_axle()
#     added so config/robot.json can be checked against the model; comments added.
# The meshes are AgileX LIMO meshes (Apache-2.0), see ir_parking/models/limo/README.md.
"""WP1: a car-sized Ackermann robot based on the AgileX LIMO, for Gazebo Harmonic.

The original LIMO proportions are kept and the model is scaled uniformly so the
straight-ahead wheel envelope is 2.12 m wide. The numbers that decision code
needs (wheelbase, body extent, lidar mount) are recorded in config/robot.json;
tests/test_robot_model.py checks that they match the constants below.
"""

import math

from .world_builder import add as sub

ROBOT_SCALE = 2.12 / (0.168 + 2 * 0.04366261 * 1.2)
MESH_SCALE = 1.2 * ROBOT_SCALE
FOOTPRINT_LENGTH = 0.3215476 * MESH_SCALE
FOOTPRINT_WIDTH = 2.12
WHEELBASE = 0.24 * ROBOT_SCALE
TRACK = 0.168 * ROBOT_SCALE
WHEEL_CENTER = TRACK / 2 + 0.006331305 * MESH_SCALE
WHEEL_RADIUS = 0.04814471 * MESH_SCALE
WHEEL_WIDTH = 0.07466261 * MESH_SCALE
BASE_HEIGHT = WHEEL_RADIUS + 0.10 * ROBOT_SCALE
BODY_CENTER_X = (-0.1630476 + 0.1585) * MESH_SCALE / 2
BODY_CENTER_Z = (0.02437367 + 0.2535344) * MESH_SCALE / 2 - 0.15 * ROBOT_SCALE
BODY_SIZE = (FOOTPRINT_LENGTH, 0.19 * MESH_SCALE, 0.22916073 * MESH_SCALE)
STEERING_LIMIT = 0.45
JOINT_STEERING_LIMIT = 0.523598767
# The robot's visuals get their own visibility bit so its lidar does not see its own body.
ROBOT_VISIBILITY_FLAGS = 2
LIDAR_VISIBILITY_MASK = 1
# Conservative envelope containing steered tyres as well as the chassis.
STEERED_WIDTH = 2 * (WHEEL_CENTER + math.hypot(WHEEL_RADIUS, WHEEL_WIDTH / 2))
LIDAR_POSITION = (0.1236 * ROBOT_SCALE, 0.0, BASE_HEIGHT - 0.01 * ROBOT_SCALE)   # in the model frame
LIDAR_BEAMS = 360
LIDAR_RATE_HZ = 10
LIDAR_RANGE_M = (0.12, 20.0)
LIDAR_NOISE_STD_M = 0.008


def geometry_from_rear_axle():
    """Body extent and lidar mount relative to the rear axle (the robot's reference point)."""
    rear_axle_x = -WHEELBASE / 2
    centre = BODY_CENTER_X - rear_axle_x
    return {
        "wheelbase_m": WHEELBASE,
        "body_back_m": centre - FOOTPRINT_LENGTH / 2,
        "body_front_m": centre + FOOTPRINT_LENGTH / 2,
        "body_width_m": FOOTPRINT_WIDTH,
        "moving_width_m": STEERED_WIDTH,
        "lidar_mount_m": [LIDAR_POSITION[0] - rear_axle_x, 0.0, LIDAR_POSITION[2]],
        "max_steering_angle_rad": STEERING_LIMIT,
    }


def sdf_mesh(builder, link, name, asset, position=(0, 0, 0), rotation=(0, 0, 0)):
    visual = sub(link, "visual", name=name)
    sub(visual, "visibility_flags", ROBOT_VISIBILITY_FLAGS)
    sub(visual, "pose", builder.pose(position, rotation))
    mesh = sub(sub(visual, "geometry"), "mesh")
    sub(mesh, "uri", f"model://limo/meshes/{asset}")
    sub(mesh, "scale", " ".join([str(MESH_SCALE)] * 3))


def inertia(link, mass, diagonal):
    inertial = sub(link, "inertial")
    sub(inertial, "mass", mass)
    tensor = sub(inertial, "inertia")
    for name, value in zip(("ixx", "iyy", "izz"), diagonal):
        sub(tensor, name, value)
    for name in ("ixy", "ixz", "iyz"):
        sub(tensor, name, 0)


def add_robot(builder, spawn_x, spawn_y, spawn_yaw):
    """Add the robot to the world. The spawn pose is the model origin (body centre between the axles)."""
    model = sub(builder.world, "model", name="parking_robot", canonical_link="base_link")
    sub(model, "static", "false")
    sub(model, "self_collide", "false")
    sub(model, "pose", builder.pose((spawn_x, spawn_y, 0.03), (0, 0, spawn_yaw)))
    base = sub(model, "link", name="base_link")
    sub(base, "pose", builder.pose((0, 0, BASE_HEIGHT)))
    base_mass = 4.34 * ROBOT_SCALE**3
    bx, by, bz = BODY_SIZE
    inertia(base, base_mass, [base_mass * (by * by + bz * bz) / 12,
                              base_mass * (bx * bx + bz * bz) / 12,
                              base_mass * (bx * bx + by * by) / 12])
    sub(base.find("inertial"), "pose", builder.pose((BODY_CENTER_X, 0, BODY_CENTER_Z)))
    navigation_frame = sub(model, "frame", name="rear_axle", attached_to="base_link")
    sub(navigation_frame, "pose", builder.pose((-WHEELBASE / 2, 0, 0)), relative_to="__model__")
    sdf_mesh(builder, base, "limo_body", "limo_base_medium.dae", (0, 0, -0.15 * ROBOT_SCALE), (0, 0, math.pi / 2))
    builder.box(base, "chassis", BODY_SIZE, (BODY_CENTER_X, 0, BODY_CENTER_Z), "0.1 0.1 0.1 1")
    base.remove(base.findall("visual")[-1])          # keep the box as collision only
    for end, x in (("front", WHEELBASE / 2), ("rear", -WHEELBASE / 2)):
        for side, y in (("left", WHEEL_CENTER), ("right", -WHEEL_CENTER)):
            name = f"{end}_{side}_wheel"
            parent = "base_link"
            if end == "front":
                parent = f"front_{side}_knuckle"
                knuckle = sub(model, "link", name=parent)
                sub(knuckle, "pose", builder.pose((x, TRACK / 2 if side == "left" else -TRACK / 2, WHEEL_RADIUS)))
                inertia(knuckle, 0.25 * ROBOT_SCALE**3, [v * ROBOT_SCALE**5 for v in (0.00525, 0.00035, 0.00525)])
                steering = sub(model, "joint", name=f"front_{side}_steering_joint", type="revolute")
                sub(steering, "parent", "base_link")
                sub(steering, "child", parent)
                axis = sub(steering, "axis")
                sub(axis, "xyz", "0 0 1", expressed_in="__model__")
                limit = sub(axis, "limit")
                for tag, value in (("lower", -JOINT_STEERING_LIMIT), ("upper", JOINT_STEERING_LIMIT),
                                   ("effort", 1500), ("velocity", 1.5)):
                    sub(limit, tag, value)
            link = sub(model, "link", name=name)
            sub(link, "pose", builder.pose((x, y, WHEEL_RADIUS), (-math.pi / 2, 0, 0)))
            mass, radius, width = 0.5 * ROBOT_SCALE**3, WHEEL_RADIUS, WHEEL_WIDTH
            transverse = mass * (3 * radius**2 + width**2) / 12
            inertia(link, mass, [transverse, transverse, mass * radius**2 / 2])
            builder.cylinder(link, "tire", radius, width, (0, 0, 0), "0.035 0.04 0.045 1")
            link.remove(link.findall("visual")[-1])
            sign = 1 if side == "left" else -1
            sdf_mesh(builder, link, "limo_wheel", "limo_wheel_medium.dae",
                     (0, 0, -sign * 0.006331305 * MESH_SCALE), (math.pi / 2 if side == "left" else -math.pi / 2, 0, 0))
            ode = sub(sub(sub(link.find("collision"), "surface"), "friction"), "ode")
            # Zero slip: with a non-zero force-dependent slip the car-sized mass made wheel
            # odometry overstate distance travelled (finding from the earlier repo).
            for tag, value in (("mu", 0.9), ("mu2", 0.9), ("slip1", 0.0), ("slip2", 0.0)):
                sub(ode, tag, value)
            joint = sub(model, "joint", name=name + "_joint", type="revolute")
            sub(joint, "parent", parent)
            sub(joint, "child", name)
            axis = sub(joint, "axis")
            sub(axis, "xyz", "0 1 0", expressed_in=parent if end == "front" else "__model__")
            limit = sub(axis, "limit")
            sub(limit, "lower", "-1e16")
            sub(limit, "upper", "1e16")
            sub(limit, "effort", 800)
            sub(limit, "velocity", 20)
            sub(sub(axis, "dynamics"), "damping", 0.02)

    # One 2D lidar on top of the robot.
    lidar_link = sub(model, "link", name="lidar_link")
    sub(lidar_link, "pose", builder.pose(LIDAR_POSITION))
    inertia(lidar_link, 0.05, [0.0001] * 3)
    joint = sub(model, "joint", name="lidar_link_fixed", type="fixed")
    sub(joint, "parent", "base_link")
    sub(joint, "child", "lidar_link")
    lidar = sub(lidar_link, "sensor", name="lidar", type="gpu_lidar")
    sub(lidar, "topic", "/robot/scan")
    sub(lidar, "gz_frame_id", "lidar_link")
    sub(lidar, "always_on", "true")
    sub(lidar, "update_rate", LIDAR_RATE_HZ)
    sub(lidar, "visualize", "false")
    ray = sub(lidar, "lidar")
    sub(ray, "visibility_mask", LIDAR_VISIBILITY_MASK)
    horizontal = sub(sub(ray, "scan"), "horizontal")
    # 360 beams over a full turn, without repeating the -pi/+pi beam.
    for tag, value in (("samples", LIDAR_BEAMS), ("resolution", 1), ("min_angle", -math.pi),
                       ("max_angle", math.pi - 2 * math.pi / LIDAR_BEAMS)):
        sub(horizontal, tag, value)
    ranges = sub(ray, "range")
    for tag, value in (("min", LIDAR_RANGE_M[0]), ("max", LIDAR_RANGE_M[1]), ("resolution", 0.01)):
        sub(ranges, tag, value)
    noise = sub(ray, "noise", type="gaussian")
    sub(noise, "mean", 0)
    sub(noise, "stddev", LIDAR_NOISE_STD_M)

    # Contact sensor on the chassis: EVALUATION ONLY (bridged to /evaluation/contacts).
    bumper = sub(base, "sensor", name="bumper_contact", type="contact")
    sub(bumper, "topic", "/robot/contacts")
    sub(bumper, "always_on", "true")
    sub(bumper, "update_rate", 30)
    sub(sub(bumper, "contact"), "collision", "chassis_collision")

    drive = sub(model, "plugin", filename="gz-sim-ackermann-steering-system",
                name="gz::sim::systems::AckermannSteering")
    for side in ("left", "right"):
        # The plugin uses the first wheel listed on each side for odometry: use the rear
        # wheels, so the odometry is that of the rear axle.
        for end in ("rear", "front"):
            sub(drive, side + "_joint", f"{end}_{side}_wheel_joint")
    sub(drive, "left_steering_joint", "front_left_steering_joint")
    sub(drive, "right_steering_joint", "front_right_steering_joint")
    for tag, value in (("wheel_separation", 2 * WHEEL_CENTER), ("wheel_radius", WHEEL_RADIUS),
                       ("wheel_base", WHEELBASE), ("kingpin_width", TRACK),
                       ("steering_limit", STEERING_LIMIT), ("steer_p_gain", 5.0),
                       ("topic", "/robot/cmd_vel"), ("odom_topic", "/robot/odom"),
                       ("tf_topic", "/robot/tf"), ("frame_id", "odom"),
                       ("child_frame_id", "rear_axle"), ("odom_publish_frequency", 30),
                       ("max_velocity", 2.4), ("min_velocity", -0.8),
                       ("max_acceleration", 0.5), ("min_acceleration", -0.5)):
        sub(drive, tag, value)

    # Exact simulator pose of the rear axle: EVALUATION ONLY (bridged to /evaluation/ground_truth_odom).
    truth = sub(model, "plugin", filename="gz-sim-odometry-publisher-system",
                name="gz::sim::systems::OdometryPublisher")
    sub(truth, "odom_topic", "/robot/ground_truth_odom")
    sub(truth, "odom_frame", "world")
    sub(truth, "robot_base_frame", "ground_truth_rear_axle")
    sub(truth, "xyz_offset", f"{-WHEELBASE / 2} 0 0")
    sub(truth, "odom_publish_frequency", 20)
    return model
