import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg = 'sample_rover'
    pkg_share = get_package_share_directory(pkg)

    # -------------------- Launch args --------------------
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_share, 'worlds', 'room.world'),
        description='Absolute path to Gazebo world file'
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock'
    )
    log_world = LogInfo(msg=['Launching Gazebo with world: ', world])

    # -------------------- Robot description --------------------
    xacro_file = os.path.join(pkg_share, 'urdf', 'rover.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }]
    )

    # -------------------- Gazebo --------------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', world]}.items()
    )

    # -------------------- Spawn rover --------------------
    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string', robot_description,
            '-name', 'sample_rover',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.15',
        ],
        output='screen'
    )

    # Gazebo Harmonic rgbd_camera may stamp frames as
    # sample_rover/camera_link/depth_camera. Alias it to camera_link so RViz/TF works.
    camera_frame_alias = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--frame-id', 'camera_link',
            '--child-frame-id', 'sample_rover/camera_link/depth_camera',
        ],
        output='screen'
    )

    # -------------------- ROS <-> GZ bridge --------------------
    # Direction syntax (ros_gz_bridge):
    #   ROS -> GZ : /topic@ros_type]gz_type
    #   GZ  -> ROS: /topic@ros_type[gz_type
    #   Bidir     : /topic@ros_type@gz_type
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            # Clock
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # Cmd vel (ROS -> Gazebo)
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            # Odometry + TF
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            # Joint states
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            # IMU
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            # Depth camera (rgbd_camera sensor publishes these under <topic>)
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        declare_world,
        declare_use_sim_time,
        log_world,
        robot_state_publisher,
        gazebo,
        spawn_rover,
        bridge,
        camera_frame_alias,
    ])
