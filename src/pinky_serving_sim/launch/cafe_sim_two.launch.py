"""Two Pinky robots (서빙 1, 서빙 2) in ONE MuJoCo cafe.

Robots and their ROS_DOMAIN_IDs come from config/robots.yaml in the workspace (the file
pinky_dashboard reads). pinky_serving_sim/multi_sim.py simulates every robot in the same world
and publishes each robot's topics in its own domain; robot_state_publisher (and Nav2 with nav:=true)
run once per robot in that robot's domain. The robots see each other on the lidar and bump.

    ros2 launch pinky_serving_sim cafe_sim_two.launch.py             # viewer window, no Nav2
    ros2 launch pinky_serving_sim cafe_sim_two.launch.py nav:=true   # + Nav2 per robot (AMCL at each start_pose)
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, \
    OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = Path(get_package_share_directory('pinky_serving_sim'))


def default_robots_file():
    # <ws>/install/pinky_serving_sim/share/pinky_serving_sim -> <ws>/config/robots.yaml
    return str(PKG.parents[3] / 'config' / 'robots.yaml')


def setup(context):
    from pinky_mujoco.description import expand_urdf
    from pinky_serving_sim.tray import add_tray

    cfg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    robots = yaml.safe_load(Path(cfg('robots')).read_text())['robots']
    for robot in robots:             # sim domains only (robots.yaml sim_domain_id): never a real robot's domain
        robot['domain_id'] = int(robot.get('sim_domain_id', robot['domain_id']))
    urdf = add_tray(expand_urdf(mappings={'cam_tilt_deg': '8', 'screen_tilt_deg': '-25'}),
                    PKG / 'config' / 'cafe_layout.yaml')
    out = Path.home() / '.cache/pinky_mujoco/cafe_multi'
    out.mkdir(parents=True, exist_ok=True)
    urdf_path = out / 'robot.urdf'
    urdf_path.write_text(urdf)

    cmd = ['ros2', 'run', 'pinky_serving_sim', 'multi_sim', '--robots', cfg('robots'),
           '--urdf-file', str(urdf_path), '--output-dir', str(out)]
    if cfg('viewer').lower() == 'true':
        cmd.append('--viewer')
    if cfg('camera').lower() != 'true':
        cmd.append('--no-camera')
    env = {}
    if cfg('use_gpu').lower() != 'true':
        cmd.append('--simple-render')
        env = {'MUJOCO_GL': 'glfw', 'LIBGL_ALWAYS_SOFTWARE': '1', '__GLX_VENDOR_LIBRARY_NAME': 'mesa'}
    actions = [ExecuteProcess(cmd=cmd, output='screen', additional_env=env, name='multi_sim')]
    for robot in robots:
        if robot.get('namespace'):
            raise RuntimeError(f"{robot['id']}: cafe_sim_two supports the domain_id split only (namespace '')")
        domain = SetEnvironmentVariable('ROS_DOMAIN_ID', str(robot['domain_id']))
        actions.append(GroupAction(scoped=True, actions=[domain, Node(
            package='robot_state_publisher', executable='robot_state_publisher', output='screen',
            parameters=[{'robot_description': urdf, 'use_sim_time': True}])]))
        if cfg('nav').lower() == 'true':     # timer outside the group: the group's environment is gone when it fires
            actions.append(TimerAction(period=4.0, actions=[GroupAction(scoped=True, actions=[
                domain, IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(PKG / 'launch' / 'cafe_nav.launch.py')),
                    launch_arguments={'start_pose': robot.get('start_pose', 'pickup_1'),
                                      'use_sim_time': 'true'}.items())])]))
        print(f"[cafe_sim_two] {robot['name']} ({robot['id']}): ROS_DOMAIN_ID={robot['domain_id']} "
              f"start={robot.get('start_pose', 'pickup_1')}")
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value=default_robots_file()),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('viewer', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('use_gpu', default_value='false'),
        OpaqueFunction(function=setup),
    ])
