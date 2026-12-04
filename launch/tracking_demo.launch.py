"""Launch simulation and the explicit known-scene WP6 tracking experiment."""
import json
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]


def setup(context):
    arg = lambda name:LaunchConfiguration(name).perform(context)
    path = str(Path(arg('path_file')).resolve())
    fixture = json.loads(Path(path).read_text())
    start = ','.join(str(v) for v in fixture['model_start'])
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ROOT/'launch/simulation.launch.py')),
                                   launch_arguments={'start':start,'gui':arg('gui'),'rviz':arg('rviz')}.items())
    runner = Node(executable=sys.executable,package=None,output='screen',
                  arguments=[str(ROOT/'scripts/run_tracking_demo.py')],
                  parameters=[{'path_file':path,'output_root':arg('output_root')}])
    actions = [sim,runner,RegisterEventHandler(OnProcessExit(target_action=runner,
                 on_exit=[EmitEvent(event=Shutdown(reason='Tracking experiment finished'))]))]
    if arg('obstacle_test') == 'true':
        actions.append(ExecuteProcess(cmd=[sys.executable,str(ROOT/'scripts/test_tracking_obstacle.py'),
                                           arg('output_root'),'--latest'],output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('path_file'),
                              DeclareLaunchArgument('output_root',default_value=str(ROOT/'results/tracking')),
                              DeclareLaunchArgument('gui',default_value='true'),
                              DeclareLaunchArgument('obstacle_test',default_value='false'),
                              DeclareLaunchArgument('rviz',default_value='false'),OpaqueFunction(function=setup)])
