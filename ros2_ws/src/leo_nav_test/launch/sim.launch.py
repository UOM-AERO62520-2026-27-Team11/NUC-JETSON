"""Gazebo world + Leo Rover for the navigation tests (laptop).

Starts:
  * Gazebo (running, not paused) with leo_room.sdf (8 x 8 m room, boxes, pillars)
  * the Leo Rover (leo_sim.urdf.xacro, which includes the simulated RPLidar)
    spawned at x, y, yaw
  * robot_state_publisher, ROS <-> Gazebo bridges (clock, cmd_vel, odom, tf,
    joint_states, scan, ground truth)
  * scan_footprint_filter (/scan -> /scan_filtered)

Odometry in sim: Gazebo's DiffDrive plugin integrates the WHEEL motion and
publishes /odom + TF odom -> base_footprint. It has no IMU in it, so it plays
the same role as /wheel_odom on the real rover (including slip errors when
the skid-steer robot turns).

Ground truth: a Gazebo OdometryPublisher plugin publishes the real model
pose on /sim/ground_truth (nav_msgs/Odometry), which
nav_test_logger uses to compute the TRUE error at each goal.

  ros2 launch leo_nav_test sim.launch.py                 # with Gazebo window
  ros2 launch leo_nav_test sim.launch.py gui:=false      # server only
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    world = lc('world')
    if not os.path.isabs(world):
        world = os.path.join(get_package_share_directory('leo_gz_worlds'), 'worlds', world)
    gz_args = f'-r {world}'
    if lc('gui').lower() not in ('true', '1'):
        gz_args = f'-r -s --headless-rendering {world}'

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    # Stock Leo sim model + a ground-truth pose plugin (see urdf/leo_nav_sim.urdf.xacro).
    robot_desc = xacro.process(os.path.join(
        get_package_share_directory('leo_nav_test'), 'urdf', 'leo_nav_sim.urdf.xacro'),
        mappings={'robot_ns': ''})

    # Skid-steer calibration, like the real firmware's angular_velocity_multiplier
    # (1.76 on the rover): the wheels slip when turning, so the robot turns less
    # than the wheel speeds suggest. Using the *effective* separation for both the
    # commands and the odometry makes Gazebo's wheel odometry honest about turns.
    # 0.40 = 0.358 x 1.11, measured in leo_room (see docs, "sim calibration").
    stock = '<wheel_separation>0.358</wheel_separation>'
    if stock not in robot_desc:
        raise RuntimeError('leo_description changed: wheel_separation 0.358 not found')
    robot_desc = robot_desc.replace(
        stock, f"<wheel_separation>{lc('sim_wheel_separation')}</wheel_separation>")

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               name='robot_state_publisher', output='both',
               parameters=[{'use_sim_time': True, 'robot_description': robot_desc}])

    spawn = Node(package='ros_gz_sim', executable='create', name='spawn_leo', output='both',
                 arguments=['-topic', 'robot_description', '-name', 'leo_rover',
                            '-x', lc('x'), '-y', lc('y'), '-z', '0.05', '-Y', lc('yaw')])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='sim_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/imu/data_raw@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/sim/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        parameters=[{'use_sim_time': True}])

    scan_filter = Node(package='leo_nav_test', executable='scan_footprint_filter',
                       name='scan_footprint_filter', output='screen',
                       parameters=[{'use_sim_time': True}])

    return [gazebo, rsp, spawn, bridge, scan_filter]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='leo_room.sdf',
                              description='World file in leo_gz_worlds/worlds, or a full path'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('x', default_value='0.0', description='spawn x (m, world)'),
        DeclareLaunchArgument('y', default_value='0.0', description='spawn y (m, world)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='spawn yaw (rad, world)'),
        DeclareLaunchArgument('sim_wheel_separation', default_value='0.40',
                              description='effective skid-steer wheel separation (m); stock model 0.358'),
        OpaqueFunction(function=setup),
    ])
