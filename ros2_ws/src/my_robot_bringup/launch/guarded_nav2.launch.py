# guarded_nav2.launch.py
#
# Nav2 (stock bringup: AMCL, map server, planner, controller, smoother,
# behaviours) plus the turn guard in front of the motors. Included by
# master_navigation.launch.py; launch it alone only for tests.
#
# With use_turn_guard:=true (the default), Nav2's FINAL outputs move off /cmd_vel:
#   velocity_smoother  cmd_vel_smoothed -> /cmd_vel_nav2   (normal driving)
#   behavior_server    cmd_vel          -> /cmd_vel_nav2   (Spin, BackUp, DriveOnHeading)
# and turn_guard is the only Nav2-side publisher of /cmd_vel. The remaps are
# scoped to this group, so nothing outside Nav2 is renamed, and the internal
# controller -> /cmd_vel_nav -> smoother link is untouched.
# tools/test_turn_guard_routing.py launches THIS file and checks who publishes what.
#
# use_turn_guard:=false is the old behaviour: Nav2 publishes /cmd_vel directly.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

# Both final command publishers in Nav2 Humble's navigation_launch.py.
GUARD_REMAPS = [('cmd_vel_smoothed', '/cmd_vel_nav2'),
                ('behavior_server:cmd_vel', '/cmd_vel_nav2')]


def generate_launch_description():
    bringup = os.path.join(get_package_share_directory('nav2_bringup'), 'launch',
                           'bringup_launch.py')
    guard_cfg = os.path.join(get_package_share_directory('my_robot_bringup'), 'config',
                             'turn_guard.yaml')
    args = [DeclareLaunchArgument(n, default_value=d) for n, d in (
        ('map', ''), ('params_file', ''), ('use_sim_time', 'false'),
        ('log_level', 'info'), ('use_turn_guard', 'true'), ('use_composition', 'True'))]

    def nav2():
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={k: LaunchConfiguration(k) for k in (
                'map', 'params_file', 'use_sim_time', 'log_level', 'use_composition')}.items())

    guarded = GroupAction(
        condition=IfCondition(LaunchConfiguration('use_turn_guard')),
        actions=[SetRemap(src=s, dst=d) for s, d in GUARD_REMAPS] + [nav2()])
    direct = GroupAction(
        condition=UnlessCondition(LaunchConfiguration('use_turn_guard')),
        actions=[nav2()])
    guard = Node(package='rover_core', executable='turn_guard', name='turn_guard',
                 parameters=[guard_cfg], respawn=True, respawn_delay=1.0, output='screen',
                 condition=IfCondition(LaunchConfiguration('use_turn_guard')))
    return LaunchDescription(args + [guarded, direct, guard])
