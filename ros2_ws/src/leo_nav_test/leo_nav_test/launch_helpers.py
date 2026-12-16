"""Shared pieces for the leo_nav_test launch files.

Every test launch has the argument sim:=true|false. It decides:
  use_sim_time    true (Gazebo clock)       | false
  odometry topic  /odom (Gazebo DiffDrive)  | /wheel_odom (rover firmware)
  RViz            opened by default         | not opened (the NUC has no screen)
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'leo_nav_test'


def share(*parts):
    return os.path.join(get_package_share_directory(PKG), *parts)


def is_true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def common_settings(context):
    """(use_sim_time, odom_topic, open_rviz) from the sim / rviz launch arguments."""
    sim = is_true(context, 'sim')
    rviz_arg = LaunchConfiguration('rviz').perform(context).strip().lower()
    rviz = sim if rviz_arg in ('', 'auto') else rviz_arg in ('true', '1', 'yes')
    return sim, ('/odom' if sim else '/wheel_odom'), rviz


def safety_nodes(use_sim_time, cmd_vel_in='cmd_vel_smoothed', with_smoother=True):
    """velocity_smoother (optional) + collision_monitor + estop_gate, and the lifecycle node names."""
    safety = share('config', 'safety.yaml')
    nodes, names = [], []
    if with_smoother:
        nodes.append(Node(
            package='nav2_velocity_smoother', executable='velocity_smoother',
            name='velocity_smoother', output='screen',
            parameters=[safety, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', 'cmd_vel_nav')]))
        names.append('velocity_smoother')
    nodes.append(Node(
        package='nav2_collision_monitor', executable='collision_monitor',
        name='collision_monitor', output='screen',
        parameters=[safety, {'use_sim_time': use_sim_time, 'cmd_vel_in_topic': cmd_vel_in}]))
    names.append('collision_monitor')
    # Not a lifecycle node: it runs from the start, so a STOP works even while Nav2 boots.
    nodes.append(Node(package=PKG, executable='estop_gate', name='estop_gate', output='screen',
                      parameters=[{'use_sim_time': use_sim_time}]))
    return nodes, names


def nav2_nodes(params_file, bt_xml, use_sim_time, odom_topic, with_behaviors):
    """The Nav2 servers used by tests 1 and 3 (no AMCL, no map_server, no docking)."""
    over = {'use_sim_time': use_sim_time}
    p = [params_file, over]
    nodes = [
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen',
             parameters=[params_file, dict(over, odom_topic=odom_topic)],
             remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=p),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen',
             parameters=[params_file, dict(over, odom_topic=odom_topic,
                                           default_nav_to_pose_bt_xml=bt_xml)]),
    ]
    names = ['controller_server', 'planner_server', 'bt_navigator']
    if with_behaviors:
        nodes.append(Node(package='nav2_behaviors', executable='behavior_server',
                          name='behavior_server', output='screen', parameters=p,
                          remappings=[('cmd_vel', 'cmd_vel_nav')]))
        names.append('behavior_server')
    return nodes, names


def lifecycle_manager(name, node_names, use_sim_time):
    return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name=name, output='screen',
                parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                             'node_names': node_names, 'bond_timeout': 10.0}])


def slam(use_sim_time):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'use_sim_time': str(use_sim_time).lower(),
                          'slam_params_file': share('config', 'slam_toolbox.yaml')}.items())


def logger(test_name, global_frame, use_sim_time):
    params = {'use_sim_time': use_sim_time, 'test_name': test_name,
              'global_frame': global_frame,
              'truth_topic': '/sim/ground_truth' if use_sim_time else ''}
    return Node(package=PKG, executable='nav_test_logger', name='nav_test_logger',
                output='screen', parameters=[params])


def rviz(fixed_frame, use_sim_time):
    """RViz with the shared config, its Fixed Frame set to odom (test 1) or map (tests 2/3)."""
    with open(share('rviz', 'nav_test.rviz')) as f:
        text = f.read().replace('__FIXED_FRAME__', fixed_frame)
    fd, path = tempfile.mkstemp(prefix=f'leo_nav_test_{fixed_frame}_', suffix='.rviz')
    with os.fdopen(fd, 'w') as f:
        f.write(text)
    return Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                arguments=['-d', path], parameters=[{'use_sim_time': use_sim_time}])
