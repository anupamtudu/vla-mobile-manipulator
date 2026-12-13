from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EqualsSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_pkg = FindPackageShare('mobile_manipulator_navigation')
    slam_pkg = FindPackageShare('slam_toolbox')

    use_sim_time = LaunchConfiguration('use_sim_time')
    teleop = LaunchConfiguration('teleop')
    slam_params_file = LaunchConfiguration('slam_params_file')
    joy_params_file = LaunchConfiguration('joy_params_file')

    is_joystick = EqualsSubstitution(teleop, 'joystick')
    is_keyboard = EqualsSubstitution(teleop, 'keyboard')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Isaac Sim) clock',
        ),
        DeclareLaunchArgument(
            'teleop',
            default_value='joystick',
            choices=['joystick', 'keyboard', 'none'],
            description='Teleoperation mode: joystick, keyboard, or none',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=PathJoinSubstitution(
                [nav_pkg, 'config', 'nova_slam_params.yaml']
            ),
            description='Full path to slam_toolbox parameters YAML file',
        ),
        DeclareLaunchArgument(
            'joy_params_file',
            default_value=PathJoinSubstitution(
                [nav_pkg, 'config', 'joy_teleop.yaml']
            ),
            description='Full path to teleop_twist_joy parameters YAML file',
        ),

        Node(
            package='mobile_manipulator_navigation',
            executable='scan_sanitizer.py',
            name='scan_sanitizer',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # Switch to 'online_sync_launch.py' if you prefer synchronous SLAM
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [slam_pkg, 'launch', 'online_async_launch.py']
                )
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': slam_params_file,
            }.items(),
        ),

        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            condition=IfCondition(is_joystick),
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            output='screen',
            condition=IfCondition(is_joystick),
            parameters=[joy_params_file, {'use_sim_time': use_sim_time}],
        ),

        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop_twist_keyboard',
            output='screen',
            prefix='gnome-terminal --',
            condition=IfCondition(is_keyboard),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
