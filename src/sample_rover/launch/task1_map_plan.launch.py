import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """
    Task 1 (all-in-one): Gazebo room + depth camera + depth->scan + SLAM + Nav2.

    After launch:
      - Drive around (teleop) to build the map, OR
      - Send Nav2 goals in RViz2 ("2D Goal Pose") to plan/navigate while mapping.

    For a cleaner workflow you can also run the pieces separately (see README).
    """
    pkg_share = get_package_share_directory('sample_rover')
    nav2_share = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    slam_params = LaunchConfiguration('slam_params_file')
    nav2_params = LaunchConfiguration('nav2_params_file')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_share, 'worlds', 'room.world')
    )
    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml')
    )
    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    )

    # 1) Simulation (Gazebo + robot + bridges)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': world,
            'use_sim_time': use_sim_time,
        }.items()
    )

    # 2) Depth image -> LaserScan (/scan)
    depth_to_scan = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'depth_to_scan.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # 3) SLAM Toolbox (provides /map and map->odom)
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params,
        }.items()
    )

    # 4) Nav2 navigation stack (planner/controller/bt_navigator/etc.)
    #    Delayed slightly so sim/topics are up.
    nav2 = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params,
                    'autostart': 'true',
                }.items()
            )
        ]
    )

    # 5) RViz2 with Nav2 default view
    rviz = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'rviz_launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                }.items()
            )
        ]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_world,
        declare_slam_params,
        declare_nav2_params,
        sim,
        depth_to_scan,
        slam,
        nav2,
        rviz,
    ])
