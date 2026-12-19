"""Show Pinky Pro + accessories in RViz with joint sliders.

Example:
    ros2 launch pinky_cafe_description view_robot.launch.py              # bumper + cup holder
    ros2 launch pinky_cafe_description view_robot.launch.py show_cup:=true
    ros2 launch pinky_cafe_description view_robot.launch.py bumper_enabled:=false cup_holder_enabled:=false
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    os.environ['QT_AUTO_SCREEN_SCALE_FACTOR'] = '0'
    share = FindPackageShare('pinky_cafe_description')

    description = Command([
        # quoted: the install path may contain spaces
        'xacro "', PathJoinSubstitution([share, 'urdf', 'robot.urdf.xacro']), '"',
        ' cam_tilt_deg:=', LaunchConfiguration('cam_tilt_deg'),
        ' bumper_enabled:=', LaunchConfiguration('bumper_enabled'),
        ' cup_holder_enabled:=', LaunchConfiguration('cup_holder_enabled'),
        ' show_cup:=', LaunchConfiguration('show_cup'),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('cam_tilt_deg', default_value='8'),
        DeclareLaunchArgument('bumper_enabled', default_value='true'),
        DeclareLaunchArgument('cup_holder_enabled', default_value='true'),
        DeclareLaunchArgument('show_cup', default_value='false'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'view_robot.rviz'])],
            on_exit=Shutdown(),
        ),
    ])
