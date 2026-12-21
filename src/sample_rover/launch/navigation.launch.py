import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('sample_rover')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    map_yaml = LaunchConfiguration('map')
    slam = LaunchConfiguration('slam')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'nav2_params.yaml'),
        description='Nav2 params file'
    )
    declare_map = DeclareLaunchArgument(
        'map',
        default_value='',
        description='Full path to map yaml (required when slam:=false)'
    )
    declare_slam = DeclareLaunchArgument(
        'slam',
        default_value='False',
        description='Run SLAM (True) or localization with a map (False)'
    )

    # Nav2 bringup (navigation + optional slam/localization)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'slam': slam,
            'map': map_yaml,
        }.items()
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_params,
        declare_map,
        declare_slam,
        nav2,
    ])
