"""Gazebo world with the robot, the ROS-Gazebo bridge and the robot description.

    ros2 launch launch/simulation.launch.py [gui:=false] [rviz:=true] [world:=<sdf>] [start:=x,y,yaw_deg]
                                            [case:=s3]

case starts the robot in the aisle just before that test bay.
start moves the robot's model origin before the world is loaded; the generated
world file itself is not changed.
"""

import json
import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROJECT = Path(__file__).resolve().parents[1]


def world_with_start(world, start):
    x, y, yaw_deg = (float(v) for v in start.split(","))
    tree = ET.parse(world)
    robot = tree.getroot().find("world/model[@name='parking_robot']")
    robot.find("pose").text = f"{x} {y} 0.03 0 0 {math.radians(yaw_deg)}"
    out = Path(tempfile.mkdtemp(prefix="parking_world_"))/Path(world).name
    tree.write(out, encoding="utf-8", xml_declaration=True)
    return out


def case_start(name):
    cases = json.loads((PROJECT/"config/scene_ground_truth.json").read_text())["scenarios"]
    match = [c for c in cases if c["id"].lower() == name.lower()]
    if not match:
        raise RuntimeError(f"unknown case {name}; choose from {', '.join(c['id'] for c in cases)}")
    return ",".join(str(v) for v in match[0]["spawn_model_x_y_yaw_deg"])


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    world = Path(arg("world") or PROJECT/"worlds/parking_lot.sdf").resolve()
    start = arg("start") or (case_start(arg("case")) if arg("case") else "")
    if start:
        world = world_with_start(world, start)
    gz = ["gz", "sim", "-r", "-v", "1"] + (["-s", "--headless-rendering"] if arg("gui") == "false" else [])
    sim = ExecuteProcess(cmd=gz + [str(world)], output="screen",
                         additional_env={"GZ_SIM_RESOURCE_PATH": str(PROJECT/"models") + os.pathsep
                                         + os.environ.get("GZ_SIM_RESOURCE_PATH", "")})
    urdf = (PROJECT/"urdf/parking_robot.urdf").read_text().replace(
        "package://parking_lot_sim/", PROJECT.as_uri() + "/")
    actions = [
        sim,
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(PROJECT/"config/bridge.yaml"), "use_sim_time": True}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf, "use_sim_time": True}]),
        RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[EmitEvent(event=Shutdown())])),
    ]
    if arg("rviz") == "true":
        actions.append(Node(package="rviz2", executable="rviz2", output="screen",
                            parameters=[{"use_sim_time": True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("gui", default_value="true"),
                              DeclareLaunchArgument("rviz", default_value="false"),
                              DeclareLaunchArgument("world", default_value=""),
                              DeclareLaunchArgument("start", default_value=""),
                              DeclareLaunchArgument("case", default_value=""),
                              OpaqueFunction(function=setup)])
