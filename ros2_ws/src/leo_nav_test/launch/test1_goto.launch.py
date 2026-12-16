"""Test 1 - go to a target pose on wheel odometry (no map, no avoidance, safety stop on).

Sim  (laptop, after sim.launch.py):  ros2 launch leo_nav_test test1_goto.launch.py
Real (NUC, after real_base.launch.py): ros2 launch leo_nav_test test1_goto.launch.py sim:=false
     + on the laptop: ros2 launch leo_nav_test rviz.launch.py frame:=odom

In RViz use "2D Goal Pose" to send a target. The robot's start pose is the
origin of odom, so there is no initial pose to set.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from leo_nav_test import launch_helpers as h


def setup(context):
    sim, odom_topic, open_rviz = h.common_settings(context)
    nav, nav_names = h.nav2_nodes(
        h.share('config', 'nav2_test1_odom.yaml'),
        h.share('behavior_trees', 'test1_goto.xml'),
        sim, odom_topic, with_behaviors=False)
    safe, safe_names = h.safety_nodes(sim)
    actions = nav + safe + [h.lifecycle_manager('lifecycle_manager_test1',
                                                nav_names + safe_names, sim)]
    if h.is_true(context, 'log'):
        actions.append(h.logger('test1_goto', 'odom', sim))
    if open_rviz:
        actions.append(h.rviz('odom', sim))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='true = Gazebo, false = real rover'),
        DeclareLaunchArgument('rviz', default_value='auto', description='auto = only in sim'),
        DeclareLaunchArgument('log', default_value='true', description='write one CSV row per goal'),
        OpaqueFunction(function=setup),
    ])
