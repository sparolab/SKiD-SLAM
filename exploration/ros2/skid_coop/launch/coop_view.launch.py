"""coop_view for one robot (ROS 2): skid_coop's coop_view.launch (ROS 1), the same arguments and defaults.

ask_missing is set from SKID_COOP_ASK_MISSING as in ROS 1 (on: the parameter is true; off or not set: no parameter,
the node's default false). With the variable on, coop_node.launch.py sends coop_node's terrain to coop/terrain_out,
which only a coop_view with ask_missing reads: start both through their launch files, with the same environment.
A value of the variable other than on or off is refused, as ROS 1's run script refuses it.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def view_params(robot, mates, mode, period_s, log_dir):
    p = {'robot': robot, 'mates': mates, 'mode': mode, 'period_s': float(period_s), 'log_dir': log_dir}
    value = os.environ.get('SKID_COOP_ASK_MISSING', 'off')
    if value not in ('on', 'off'):
        raise RuntimeError('coop_view.launch.py: SKID_COOP_ASK_MISSING must be on or off.')
    if value == 'on':
        p['ask_missing'] = True
    return p


def _node(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    robot = lc('robot')
    params = view_params(robot, lc('mates'), lc('mode'), lc('period_s'), lc('log_dir'))
    params['use_sim_time'] = lc('use_sim_time') == 'true'
    return [Node(package='skid_coop', executable='coop_view.py', name='coop_view', namespace=robot, output='screen',
                 parameters=[params])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot'),
        DeclareLaunchArgument('mates', description='the teammates, e.g. robot2,robot3'),
        DeclareLaunchArgument('mode', default_value='on'),
        DeclareLaunchArgument('period_s', default_value='2.0'),
        DeclareLaunchArgument('log_dir', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_node),
    ])
