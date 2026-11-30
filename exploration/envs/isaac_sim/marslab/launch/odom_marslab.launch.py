"""Odometry only (no planner) for one MarsLab rover: adapter + the selected odometry (default SOLiD's FAST-LIO
SLAM), with the same topics and namespace layout as gbplanner_marslab.launch.py. For runs that drive the rovers
otherwise (nodes/route_drive.py) but still need each rover's estimate, e.g. for SKiD-SLAM.

  ros2 launch launch/odom_marslab.launch.py rover:=rover2 ns:=rover2_explore
"""
import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from marslab_odometry import odometry_nodes  # noqa: E402
from scene import DEFAULT as DEFAULT_SCENE, DEFAULT_ROBOT, ROOT as ENV  # noqa: E402
from config import Robot  # noqa: E402

NODES = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'nodes'))


def stack(context):
    src = LaunchConfiguration('odometry').perform(context)
    rover = LaunchConfiguration('rover').perform(context)
    ns = LaunchConfiguration('ns').perform(context)
    sim = {'use_sim_time': True}
    scene = LaunchConfiguration('scene').perform(context)
    robot = LaunchConfiguration('robot').perform(context)
    source, odom_nodes = odometry_nodes(src, rover, sim, scene, robot)
    nodes = [Node(executable='python3', arguments=[os.path.join(NODES, 'marslab_adapter.py')], name='marslab_adapter',
                  parameters=[sim, Robot(ENV, robot).node('marslab_adapter', {'rover': rover, 'odom_source': source})],
                  output='screen')] + odom_nodes
    if not ns:
        return nodes
    return [GroupAction([PushRosNamespace(ns), SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static')] + nodes)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odometry', default_value='fastlio', description='fastlio | solid | gt | kiss'),
        DeclareLaunchArgument('robot', default_value=DEFAULT_ROBOT, description='config/robots/<robot>.yaml'),
        DeclareLaunchArgument('rover', default_value='rover', description='MarsLab rover namespace'),
        DeclareLaunchArgument('ns', default_value='', description='namespace of this stack (empty: single robot)'),
        DeclareLaunchArgument('scene', default_value=DEFAULT_SCENE, description='settings from config/scenes/<scene>/'),
        OpaqueFunction(function=stack),
    ])
