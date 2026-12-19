"""Publish robot_description and TF for Pinky Pro + accessories (no GUI).

Equivalent of the official upload_robot.launch.py without the is_sim option.
Example:
    ros2 launch pinky_cafe_description description.launch.py namespace:=robot1
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    # "robot1" -> "robot1/" for frame_prefix and joint names, "" stays "".
    prefix = PythonExpression(["'", namespace, "' + ('/' if '", namespace, "' else '')"])

    description = Command([
        # quoted: the install path may contain spaces
        'xacro "',
        PathJoinSubstitution([FindPackageShare('pinky_cafe_description'),
                              'urdf', 'robot.urdf.xacro']),
        '"',
        ' namespace:=', prefix,
        ' cam_tilt_deg:=', LaunchConfiguration('cam_tilt_deg'),
        ' bumper_enabled:=', LaunchConfiguration('bumper_enabled'),
        ' cup_holder_enabled:=', LaunchConfiguration('cup_holder_enabled'),
        ' show_cup:=', LaunchConfiguration('show_cup'),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cam_tilt_deg', default_value='8'),
        DeclareLaunchArgument('bumper_enabled', default_value='true'),
        DeclareLaunchArgument('cup_holder_enabled', default_value='true'),
        DeclareLaunchArgument('show_cup', default_value='false'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{
                'robot_description': ParameterValue(description, value_type=str),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'frame_prefix': prefix,
            }],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            namespace=namespace,
            parameters=[{
                'source_list': ['joint_states'],
                'rate': 20.0,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
