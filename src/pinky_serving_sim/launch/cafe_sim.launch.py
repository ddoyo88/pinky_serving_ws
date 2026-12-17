"""Pinky serving cafe in MuJoCo (+ Nav2 on the ground-truth map, + RViz).

  ros2 launch pinky_serving_sim cafe_sim.launch.py                   # sim + Nav2 + RViz
  ros2 launch pinky_serving_sim cafe_sim.launch.py nav:=false        # sim only (e.g. for SLAM)
  ros2 launch pinky_serving_sim cafe_sim.launch.py viewer:=false rviz:=false   # headless

Same as pinky_mujoco/launch_sim.launch.py, except the tray is added to the URDF and the robot spawns on the pickup_1 pose
(config/poses.yaml) so map coordinates equal the floor-plan coordinates (field corner = origin).
pinky_mujoco takes the spawn point only from its physics config, so a copy with the new spawn
is written next to the generated model and passed with --physics-config.
"""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = Path(get_package_share_directory('pinky_serving_sim'))


def share(pkg, *parts):
    return str(Path(get_package_share_directory(pkg)).joinpath(*parts))


def setup_sim(context):
    from pinky_mujoco.description import expand_urdf
    from pinky_serving_sim.tray import add_tray

    cfg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    urdf = expand_urdf(mappings={'cam_tilt_deg': cfg('cam_tilt_deg'), 'screen_tilt_deg': '-25'})
    if cfg('tray').lower() == 'true':
        urdf = add_tray(urdf, PKG / 'config' / 'cafe_layout.yaml')
    model_dir = Path(os.environ.get('PINKY_MODEL_DIR', str(Path.home() / '.cache/pinky_mujoco')))
    model_dir.mkdir(parents=True, exist_ok=True)
    urdf_path = model_dir / 'robot.urdf'
    urdf_path.write_text(urdf)

    spawn = yaml.safe_load((PKG / 'config' / 'poses.yaml').read_text())['poses'][cfg('spawn')]
    physics = yaml.safe_load(Path(share('pinky_mujoco', 'config', 'mujoco.yaml')).read_text())
    physics['spawn']['position'] = [spawn['x'], spawn['y'], physics['spawn']['position'][2]]
    physics_path = model_dir / 'cafe_mujoco.yaml'
    physics_path.write_text(yaml.safe_dump(physics, sort_keys=False))

    world = Path(cfg('world')).expanduser()
    use_gpu = cfg('use_gpu').lower() == 'true'
    args = ['--urdf-file', str(urdf_path), '--output-dir', str(model_dir), '--world', str(world),
            '--physics-config', str(physics_path)]
    if cfg('viewer').lower() == 'true':
        args.append('--viewer')
    if cfg('camera').lower() != 'true':
        args.append('--no-camera')
    env = {}
    if not use_gpu:
        args.append('--simple-render')
        env = {'MUJOCO_GL': 'glfw', 'LIBGL_ALWAYS_SOFTWARE': '1', '__GLX_VENDOR_LIBRARY_NAME': 'mesa'}
    print(f"[pinky_serving_sim] world={world.name} spawn={cfg('spawn')} ({spawn['x']}, {spawn['y']}) facing +x")
    return [
        Node(package='pinky_mujoco', executable='bridge', name='pinky_mujoco', arguments=args,
             output='screen', additional_env=env, parameters=[{'use_sim_time': True}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             output='screen', parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
    ]


def generate_launch_description():
    cfg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('world', default_value=str(PKG / 'worlds' / 'cafe.world')),
        DeclareLaunchArgument('map', default_value=str(PKG / 'maps' / 'cafe.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(PKG / 'params' / 'cafe_nav2_params.yaml')),
        DeclareLaunchArgument('spawn', default_value='pickup_1',
                              description='Pose name in config/poses.yaml (robot always faces +x). '
                                          'Nav2 initial pose stays at pickup_1; use cafe_nav.launch.py start_pose:= for another robot.'),
        DeclareLaunchArgument('tray', default_value='true', description='Serving tray behind the body (cafe_layout.yaml robot.tray)'),
        DeclareLaunchArgument('nav', default_value='true', description='Nav2 (AMCL + map_server) on maps/cafe.yaml'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('viewer', default_value='true', description='MuJoCo 3D window'),
        DeclareLaunchArgument('camera', default_value='true', description='Publish /camera/image_raw'),
        DeclareLaunchArgument('use_gpu', default_value='false'),
        DeclareLaunchArgument('cam_tilt_deg', default_value='8'),
    ]
    nav2 = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(share('pinky_serving_sim', 'launch', 'cafe_bringup.launch.xml')),   # + lidar collision monitor
        launch_arguments={'map': cfg('map'), 'params_file': cfg('params_file'), 'use_sim_time': 'True'}.items(),
        condition=IfCondition(cfg('nav')))
    rviz = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(share('pinky_navigation', 'launch', 'gz_nav2_view.launch.xml')),
        condition=IfCondition(cfg('rviz')))
    # Nav2 waits for /clock, /scan and odom from the simulator
    return LaunchDescription(args + [OpaqueFunction(function=setup_sim), TimerAction(period=4.0, actions=[nav2, rviz])])
