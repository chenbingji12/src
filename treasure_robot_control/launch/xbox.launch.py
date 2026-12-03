"""Start the joystick driver and the Xbox-compatible Twist controller."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device_id', default_value='0'),
        DeclareLaunchArgument('axis_linear', default_value='1'),
        DeclareLaunchArgument('axis_angular', default_value='2'),
        DeclareLaunchArgument('scale_linear', default_value='0.3'),
        DeclareLaunchArgument('scale_angular', default_value='0.8'),
        DeclareLaunchArgument('deadzone', default_value='0.10'),
        DeclareLaunchArgument('release_timeout', default_value='0.3'),
        DeclareLaunchArgument('joy_timeout', default_value='0.5'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[{
                'device_id': ParameterValue(
                    LaunchConfiguration('device_id'), value_type=int
                ),
                'deadzone': 0.15,
                'autorepeat_rate': 20.0,
                'sticky_buttons': False,
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
            }],
        ),
        Node(
            package='treasure_robot_control',
            executable='xbox_node',
            name='xbox_node',
            output='screen',
            parameters=[{
                'axis_linear': ParameterValue(
                    LaunchConfiguration('axis_linear'), value_type=int
                ),
                'axis_angular': ParameterValue(
                    LaunchConfiguration('axis_angular'), value_type=int
                ),
                'scale_linear': ParameterValue(
                    LaunchConfiguration('scale_linear'), value_type=float
                ),
                'scale_angular': ParameterValue(
                    LaunchConfiguration('scale_angular'), value_type=float
                ),
                'deadzone': ParameterValue(
                    LaunchConfiguration('deadzone'), value_type=float
                ),
                'release_timeout': ParameterValue(
                    LaunchConfiguration('release_timeout'), value_type=float
                ),
                'joy_timeout': ParameterValue(
                    LaunchConfiguration('joy_timeout'), value_type=float
                ),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
            }],
        ),
    ])
