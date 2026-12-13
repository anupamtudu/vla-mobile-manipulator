from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_pkg = FindPackageShare('mobile_manipulator_navigation')
    nav2_pkg = FindPackageShare('nav2_bringup')
    desc_pkg = FindPackageShare('mobile_manipulator_description')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_display = LaunchConfiguration('use_display')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Isaac Sim) clock',
        ),
        DeclareLaunchArgument(
            'use_display',
            default_value='true',
            description='Launch robot_state_publisher and RViz2 via display.launch.py',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=PathJoinSubstitution([nav_pkg, 'maps', 'warehouse_scene_180.yaml']),
            description='Full path to static occupancy map YAML file',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([nav_pkg, 'config', 'nav2_params.yaml']),
            description='Full path to Nav2 parameters YAML file',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically startup the Nav2 lifecycle stack',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([desc_pkg, 'launch', 'display.launch.py'])
            ),
            condition=IfCondition(use_display),
            launch_arguments={
                'use_sim_time': use_sim_time,
            }.items(),
        ),

        Node(
            package='mobile_manipulator_navigation',
            executable='scan_sanitizer.py',
            name='scan_sanitizer',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([nav2_pkg, 'launch', 'bringup_launch.py'])
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam': 'False',
                'map': map_yaml,
                'params_file': params_file,
                'autostart': autostart,
            }.items(),
        ),
    ])
