"""RViz only - for the laptop when the tests run on the real rover's NUC.

  ros2 launch leo_nav_test rviz.launch.py frame:=odom   # tests 1 and 2
  ros2 launch leo_nav_test rviz.launch.py frame:=map    # test 3

The laptop and the NUC must use the same ROS_DOMAIN_ID and be on the rover's network.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from leo_nav_test import launch_helpers as h


def setup(context):
    frame = LaunchConfiguration('frame').perform(context)
    return [h.rviz(frame, h.is_true(context, 'use_sim_time'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('frame', default_value='map', description='odom (tests 1, 2) or map (test 3)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=setup),
    ])
