"""Run the sensor-based parking mission in ROS 2 Jazzy / Gazebo Harmonic."""

import importlib.util
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    project = Path(__file__).resolve().parents[1]
    scenario = LaunchConfiguration("scenario").perform(context)
    exploration = (scenario == "overview" and LaunchConfiguration("course_mode").perform(context) == "explore"
                   and LaunchConfiguration("autostart").perform(context) == "true")
    spec = importlib.util.spec_from_file_location("parking_navigation_config",
                                                project/"scripts/navigation_config.py")
    nav_config = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(nav_config)
    robot = json.loads((project/"config/limo.json").read_text())
    settings = json.loads((project/"config/parking.json").read_text())
    neutral = {"goal_position_tolerance_m": 0.30, "goal_heading_tolerance_rad": 0.18,
               "cruise_speed_m_s": settings["single_pass_cruise_m_s"],
               "corner_speed_m_s": settings["single_pass_corner_m_s"],
               "corner_radius_m": settings["planning_radius_m"],
               "planner_min_turning_radius_m": settings["planning_radius_m"]}
    params = nav_config.parameters(project, neutral, robot)
    planner_config = params["planner_server"]["ros__parameters"]["GridBased"]
    planner_config.update(motion_model_for_search="REEDS_SHEPP", smooth_path=False,
                          tolerance=0.13, minimum_turning_radius=settings["planning_radius_m"],
                          reverse_penalty=1.5, change_penalty=0.12, max_planning_time=3.0,
                          downsample_costmap=False, lookup_table_size=8.0)
    nav = {name: params[name] for name in ("planner_server", "global_costmap")}
    if exploration:
        costmap = nav["global_costmap"]["global_costmap"]["ros__parameters"]
        padding = settings["exploration_survey_margin_m"]
        costmap.update(global_frame="odom", resolution=settings["grid_resolution_m"],
                       update_frequency=4.0, footprint_padding=padding,
                       plugins=["static_layer", "inflation_layer"])
        half_width = robot["steered_envelope_width_m"]/2+padding
        front = (robot["wheelbase_m"]+robot["footprint_size_m"][0])/2
        front += robot["footprint_center_offset_m"][0]+padding
        costmap["inflation_layer"]["inflation_radius"] = math.ceil(10*(math.hypot(front, half_width)+0.15))/10
        costmap["static_layer"].update(map_topic="/parking/planning_map")
        planner_config.update(reverse_penalty=3.0, cost_penalty=3.0)
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", prefix="parking_nav_",
                                     delete=False, encoding="utf-8") as file:
        json.dump(nav, file, indent=2)
        parameter_path = Path(file.name)
    cleanup = [parameter_path]
    filename = "parking_lot.sdf" if scenario == "overview" else f"case_{scenario.lower()}.sdf"
    scene = project/"worlds"/filename
    if LaunchConfiguration("pedestrians").perform(context) == "false":
        tree = ET.parse(scene)
        world = tree.getroot().find("world")
        for actor in world.findall("actor"):
            world.remove(actor)
        with tempfile.NamedTemporaryFile(suffix=".sdf", prefix="parking_static_", delete=False) as file:
            tree.write(file, encoding="utf-8", xml_declaration=True)
            scene = Path(file.name)
        cleanup.append(scene)
    simulator = ["gz", "sim", "-r", "-v", "2"]
    if LaunchConfiguration("gui").perform(context) == "false":
        simulator.extend(["-s", "--headless-rendering"])
    resources = str(project/"models")+os.pathsep+os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    sim = ExecuteProcess(cmd=[*simulator, str(scene)], output="screen",
                         additional_env={"GZ_SIM_RESOURCE_PATH": resources})
    planner = Node(package="nav2_planner", executable="planner_server", name="planner_server",
                   parameters=[str(parameter_path)], output="screen")
    lifecycle = Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name="parking_navigation_lifecycle", output="screen",
                     parameters=[{"use_sim_time": True, "autostart": True,
                                  "node_names": ["planner_server"], "bond_timeout": 15.0}])
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(project/"launch/mapping.launch.py")),
        launch_arguments={"rviz": LaunchConfiguration("rviz")}.items())
    def on_shutdown(event, launch_context):
        for path in cleanup:
            path.unlink(missing_ok=True)
    def monitored(process, name):
        def terminate(event, launch_context):
            if launch_context.is_shutdown:
                return []
            return [EmitEvent(event=Shutdown(reason=f"{name} exited"))]
        return [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=terminate)), process]
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=on_shutdown)),
               *monitored(sim, "Gazebo"), mapping, *monitored(planner, "Parking planner"), lifecycle]
    if exploration:
        actions.append(ExecuteProcess(
            cmd=[sys.executable, str(project/"scripts/experiment_rejection_display.py")], output="screen"))
    if LaunchConfiguration("autostart").perform(context) == "true":
        output_root = LaunchConfiguration("output_root").perform(context) or str(project/"results")
        run_directory = Path(output_root).expanduser().resolve()/datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        run_directory.mkdir(parents=True)
        if LaunchConfiguration("record_ground_truth").perform(context) == "true":
            actions.append(Node(executable=sys.executable, package=None, output="screen",
                                arguments=[str(project/"scripts/record_ground_truth.py")],
                                parameters=[{"output_file": str(run_directory/"ground_truth.csv")}]))
        localization_offset = [float(LaunchConfiguration(f"localization_offset_{axis}").perform(context))
                               for axis in ("x", "y", "yaw")]
        guard = ExecuteProcess(cmd=[sys.executable, str(project/"scripts/parking_guard.py")], output="screen")
        mission = Node(executable=sys.executable, package=None, output="screen",
                       arguments=[str(project/"scripts/parking_mission.py")],
                       parameters=[{"output_root": ParameterValue(LaunchConfiguration("output_root"), value_type=str),
                                    "run_directory": str(run_directory),
                                    "entrance_start": scenario == "overview",
                                    "course_mode": ParameterValue(LaunchConfiguration("course_mode"), value_type=str),
                                    "localization_offset": localization_offset}])
        actions.extend([*monitored(guard, "Motion guard"), *monitored(mission, "Parking mission")])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("autostart", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("pedestrians", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("scenario", default_value="overview",
                              choices=["overview", "S1", "S2", "S3", "S4", "S5", "S6"]),
        DeclareLaunchArgument("output_root", default_value=""),
        DeclareLaunchArgument("record_ground_truth", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("course_mode", default_value="explore", choices=["explore", "single_pass", "two_lap"]),
        DeclareLaunchArgument("localization_offset_x", default_value="0.0", description="Test seed offset in map x (m)"),
        DeclareLaunchArgument("localization_offset_y", default_value="0.0", description="Test seed offset in map y (m)"),
        DeclareLaunchArgument("localization_offset_yaw", default_value="0.0", description="Test seed heading offset (rad)"),
        OpaqueFunction(function=setup),
    ])
