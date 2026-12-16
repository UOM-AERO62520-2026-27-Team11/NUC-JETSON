"""Real Leo Rover base for the navigation tests (run on the NUC).

Starts:
  * RPLidar A2M12 driver (/scan, frame laser_frame)
  * static TF base_link -> laser_frame for the "top of the NUC" mount, WITH the
    90 deg fix found in the mount analysis (lidar 0 deg points to the robot's right)
  * wheel_odom_tf: TF odom -> base_footprint from /wheel_odom (wheels only)
  * scan_footprint_filter: /scan -> /scan_filtered (robot self-hits removed)

BEFORE this: turn the rover's gyro-based odom TF off (once per rover boot):
  ros2 run leo_nav_test rover_odom_tf.sh off
The rover's Raspberry Pi keeps running everything else (firmware bridge,
robot_state_publisher, /wheel_odom, /cmd_vel to the motors).

  ros2 launch leo_nav_test real_base.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('lidar', default_value='true',
                              description='false = no lidar driver (e.g. replaying a bag on the laptop)'),
        DeclareLaunchArgument('serial_port', default_value='/dev/rplidar'),
        # Top-of-NUC mount, measured 25 Nov 2026 (base_link frame: x fwd, y left, z up).
        # z is not used by the 2D tests but should be re-measured for the record.
        DeclareLaunchArgument('lidar_x', default_value='0.10'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.0435'),
        DeclareLaunchArgument('lidar_yaw', default_value='-1.5708',
                              description='rad; -1.5708 = lidar 0 deg points to the right (measured)'),
    ]

    # FindPackageShare is resolved only if the include runs, so lidar:=false works
    # on a machine without rplidar_ros (the laptop).
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('rplidar_ros'), 'launch', 'rplidar_a2m12_launch.py'])),
        launch_arguments={'serial_port': lc('serial_port'), 'frame_id': 'laser_frame'}.items(),
        condition=IfCondition(lc('lidar')))

    lidar_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='lidar_static_tf',
        arguments=['--x', lc('lidar_x'), '--y', lc('lidar_y'), '--z', lc('lidar_z'),
                   '--yaw', lc('lidar_yaw'),
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'])

    wheel_tf = Node(package='leo_nav_test', executable='wheel_odom_tf', name='wheel_odom_tf',
                    output='screen', parameters=[{'use_sim_time': False}])

    scan_filter = Node(package='leo_nav_test', executable='scan_footprint_filter',
                       name='scan_footprint_filter', output='screen',
                       parameters=[{'use_sim_time': False}])

    return LaunchDescription(args + [lidar, lidar_tf, wheel_tf, scan_filter])
