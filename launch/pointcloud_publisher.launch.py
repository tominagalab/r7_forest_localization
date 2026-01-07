from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    # Launch argument: path to parameter YAML
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([FindPackageShare('r7_forest_localization'), 'config', 'pointcloud_params.yaml']),
        description='Path to parameter YAML file'
    )

    params_file = LaunchConfiguration('params_file')

    node = Node(
        package='r7_forest_localization',
        executable='pointcloud_publisher_node',
        name='pointcloud_publisher_node',
        output='screen',
        parameters=[params_file]
    )

    return LaunchDescription([
        params_file_arg,
        node,
    ])
