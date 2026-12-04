import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_share = get_package_share_directory('mobile_manipulator_control')
    default_params = os.path.join(pkg_share, 'config', 'franka_joint_limits.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to the Franka joint limits and presets YAML file',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock (/clock) from Isaac Sim',
    )

    joint_controller_node = Node(
        package='mobile_manipulator_control',
        executable='joint_controller_node',
        name='joint_controller_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                )
            },
        ],
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        joint_controller_node,
    ])
