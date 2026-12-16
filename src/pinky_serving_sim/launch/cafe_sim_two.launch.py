"""Two Pinky robots (서빙 1, 서빙 2) for the dashboard, one cafe simulation per robot.

Robots and their ROS_DOMAIN_IDs come from config/robots.yaml in the workspace (same file
pinky_dashboard reads). Each robot runs cafe_sim.launch.py in its own domain with its own
model cache directory (the spawn point is written to a file there).

Limitation: pinky_mujoco simulates one robot, so each robot is in its own copy of the
cafe and the two robots do not see each other (fine for calibration and per-robot
navigation checks, not for traffic between robots).

    ros2 launch pinky_serving_sim cafe_sim_two.launch.py            # viewer windows, no Nav2/RViz
    ros2 launch pinky_serving_sim cafe_sim_two.launch.py nav:=true  # Nav2 per robot (AMCL starts at each robot's waiting zone)
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, \
    SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PKG = Path(get_package_share_directory('pinky_serving_sim'))


def default_robots_file():
    # <ws>/install/pinky_serving_sim/share/pinky_serving_sim -> <ws>/config/robots.yaml
    return str(PKG.parents[3] / 'config' / 'robots.yaml')


def robots_groups(context):
    cfg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    robots = yaml.safe_load(Path(cfg('robots')).read_text())['robots']
    groups = []
    for robot in robots:
        if robot.get('namespace'):
            raise RuntimeError(f"{robot['id']}: cafe_sim_two supports domain_id split only (namespace '')")
        print(f"[cafe_sim_two] {robot['name']} ({robot['id']}): ROS_DOMAIN_ID={robot['domain_id']} "
              f"spawn={robot.get('start_pose', 'waiting_1')}")
        groups.append(GroupAction(scoped=True, actions=[
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(robot['domain_id'])),
            SetEnvironmentVariable('PINKY_MODEL_DIR', str(Path.home() / '.cache/pinky_mujoco' / robot['id'])),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(PKG / 'launch' / 'cafe_sim.launch.py')),
                launch_arguments={
                    'spawn': robot.get('start_pose', 'waiting_1'),
                    'nav': cfg('nav'), 'rviz': cfg('rviz'), 'viewer': cfg('viewer'),
                    'camera': cfg('camera'), 'use_gpu': cfg('use_gpu'),
                }.items()),
        ]))
    return groups


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value=default_robots_file()),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('viewer', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('use_gpu', default_value='false'),
        OpaqueFunction(function=robots_groups),
    ])
