"""Test 3 - slam_toolbox builds the map, Nav2 plans paths on it (around obstacles).

Sim  (laptop, after sim.launch.py):  ros2 launch leo_nav_test test3_slam_nav.launch.py
Real (NUC, after real_base.launch.py): ros2 launch leo_nav_test test3_slam_nav.launch.py sim:=false
     + on the laptop: ros2 launch leo_nav_test rviz.launch.py frame:=map

In RViz use "2D Goal Pose". The map starts at the robot's start pose, so there
is no initial pose to set. Goals may be in unexplored (grey) space.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction

from leo_nav_test import launch_helpers as h


def setup(context):
    sim, odom_topic, open_rviz = h.common_settings(context)
    nav, nav_names = h.nav2_nodes(
        h.share('config', 'nav2_test3_slam.yaml'),
        h.share('behavior_trees', 'test3_slam_nav.xml'),
        sim, odom_topic, with_behaviors=True)
    safe, safe_names = h.safety_nodes(sim)
    # Give slam_toolbox a few seconds to publish map -> odom before Nav2 activates.
    nav_group = TimerAction(period=5.0, actions=nav + safe + [
        h.lifecycle_manager('lifecycle_manager_test3', nav_names + safe_names, sim)])
    actions = [h.slam(sim), nav_group]
    if h.is_true(context, 'log'):
        actions.append(h.logger('test3_slam_nav', 'map', sim))
    if open_rviz:
        actions.append(h.rviz('map', sim))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='true = Gazebo, false = real rover'),
        DeclareLaunchArgument('rviz', default_value='auto', description='auto = only in sim'),
        DeclareLaunchArgument('log', default_value='true', description='write one CSV row per goal'),
        OpaqueFunction(function=setup),
    ])
