"""Nav2 (AMCL + map_server + navigation) on the cafe map, for one robot, without the simulator.

Same Nav2 as cafe_sim.launch.py nav:=true, but the AMCL initial pose comes from a pose
name in config/poses.yaml (start_pose), so each robot (서빙 1 · 서빙 2) starts localized
where it actually stands. Run it in the robot's ROS_DOMAIN_ID.

    ROS_DOMAIN_ID=12 ros2 launch pinky_serving_sim cafe_nav.launch.py start_pose:=pickup_2
    ROS_DOMAIN_ID=11 ros2 launch pinky_serving_sim cafe_nav.launch.py use_sim_time:=false   # real robot
"""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PKG = Path(get_package_share_directory('pinky_serving_sim'))
NAV = Path(get_package_share_directory('pinky_navigation'))


def setup(context):
    cfg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    pose = yaml.safe_load((PKG / 'config' / 'poses.yaml').read_text())['poses'][cfg('start_pose')]
    params = yaml.safe_load(Path(cfg('params_file')).read_text())
    amcl = params['amcl']['ros__parameters']
    amcl['set_initial_pose'] = True
    # cafe_sim spawns every robot facing +x, so the dashboard passes yaw:=0 for a simulated robot
    yaw = float(cfg('yaw')) if cfg('yaw') else float(pose['yaw'])
    amcl['initial_pose'] = {'x': float(pose['x']), 'y': float(pose['y']), 'z': 0.0, 'yaw': yaw}
    # three goal checkers -> the stock NavigateToPose BT (no goal_checker_id) is refused by controller_server;
    # ours names general_goal_checker (dashboard 'go to' button, plain tour)
    bt = params.setdefault('bt_navigator', {}).setdefault('ros__parameters', {})
    bt.setdefault('default_nav_to_pose_bt_xml', str(PKG / 'behavior_trees' / 'navigate_to_pose.xml'))
    # one copy per domain so two robots never share a file
    out = Path.home() / '.cache' / 'pinky_serving_sim' / f"domain_{os.environ.get('ROS_DOMAIN_ID', '0')}"
    out.mkdir(parents=True, exist_ok=True)
    path = out / 'cafe_nav2_params.yaml'
    path.write_text(yaml.safe_dump(params, sort_keys=False, allow_unicode=True))
    print(f"[cafe_nav] ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')} start_pose={cfg('start_pose')} "
          f"({pose['x']}, {pose['y']}, yaw {yaw}) use_sim_time={cfg('use_sim_time')} params={path}")
    return [IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(PKG / 'launch' / 'cafe_bringup.launch.xml')),   # + collision monitor
        launch_arguments={'map': cfg('map'), 'params_file': str(path),
                          'use_sim_time': 'True' if cfg('use_sim_time').lower() == 'true' else 'False'}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_pose', default_value='pickup_1', description='Pose name in config/poses.yaml'),
        DeclareLaunchArgument('yaw', default_value='', description='Initial yaw [rad]; empty = the pose yaw'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=str(PKG / 'maps' / 'cafe.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(PKG / 'params' / 'cafe_nav2_params.yaml')),
        OpaqueFunction(function=setup),
    ])
