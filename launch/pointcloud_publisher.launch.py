from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Launch arguments
    ply_dir_arg = DeclareLaunchArgument('ply_dir', default_value='', description='Directory containing .ply/.pcd files')
    publish_rate_arg = DeclareLaunchArgument('publish_rate', default_value='1.0', description='Publish rate in Hz')
    frame_id_arg = DeclareLaunchArgument('frame_id', default_value='map', description='frame_id for published clouds')

    ply_dir = LaunchConfiguration('ply_dir')
    publish_rate = LaunchConfiguration('publish_rate')
    frame_id = LaunchConfiguration('frame_id')

    node = Node(
        package='r7_forest_localization',
        executable='pointcloud_publisher_node',
        name='pointcloud_publisher_node',
        output='screen',
        parameters=[{
            'ply_dir': ply_dir,
            'publish_rate': publish_rate,
            'frame_id': frame_id,
        }]
    )

    return LaunchDescription([
        ply_dir_arg,
        publish_rate_arg,
        frame_id_arg,
        node,
    ])
