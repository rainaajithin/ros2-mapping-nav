import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('sample_rover')

    use_sim_time = LaunchConfiguration('use_sim_time')
    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')

    params_file = os.path.join(pkg_share, 'config', 'depth_to_scan.yaml')

    depth_to_scan = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            ('depth', '/camera/depth_image'),
            ('depth_camera_info', '/camera/camera_info'),
            ('scan', '/scan'),
        ]
    )

    return LaunchDescription([
        declare_use_sim_time,
        depth_to_scan,
    ])
