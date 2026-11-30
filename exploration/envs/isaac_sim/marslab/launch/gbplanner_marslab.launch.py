"""GBPlanner (ROS 2 port) on MarsLab: adapter, elevation map, planner, PCI, follower. All on sim time.

One stack drives one MarsLab rover. `rover:=` is the rover's MarsLab namespace (rover, rover2, ...);
`ns:=` puts the whole stack, including its own TF tree (/<ns>/tf), under a namespace so several stacks
can run side by side. Without `ns` the topics are the single-robot ones (/odom, /input_pointcloud, ...)."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

import sys
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from marslab_odometry import odometry_nodes  # noqa: E402
from scene import DEFAULT as DEFAULT_SCENE, DEFAULT_ROBOT, ROOT as ENV, merged  # noqa: E402
from config import Robot  # noqa: E402

HERE = os.path.dirname(os.path.realpath(__file__))
CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'gbplanner_ros2'))
NODES = os.path.normpath(os.path.join(HERE, '..', 'nodes'))
# Environment-independent nodes shared with the other environments (envs/common/nodes).
COMMON = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'common', 'nodes'))
COMMON_NODES = ('elevation_map.py', 'follower.py', 'travel_fill.py')
# Absolute names inside GBPlanner / PCI, kept per stack.
PLANNER_REMAPS = [('/robot_status', 'robot_status'), ('/gbplanner_path', 'gbplanner_path'),
                  ('/pci_general/path_following', 'pci_general/path_following')]


def stack(context):
    src = LaunchConfiguration('odometry').perform(context)
    rover = LaunchConfiguration('rover').perform(context)
    ns = LaunchConfiguration('ns').perform(context)
    scene = LaunchConfiguration('scene').perform(context)
    robot = LaunchConfiguration('robot').perform(context)
    R = Robot(ENV, robot)   # config/robots/<robot>.yaml
    sim = {'use_sim_time': True}
    py = lambda name, extra=None: Node(executable='python3', arguments=[os.path.join(COMMON if name in COMMON_NODES else NODES, name)], name=name[:-3],
                                       parameters=[sim] + ([extra] if extra else []), output='screen')
    # The adapter publishes odom + TF world->Body_Chassis from ground truth or from the estimator's odometry.
    source, odom_nodes = odometry_nodes(src, rover, sim, scene, robot)
    nodes = [py('marslab_adapter.py', R.node('marslab_adapter', {'rover': rover, 'odom_source': source}))] + odom_nodes
    nodes += [
        py('elevation_map.py', R.node('elevation_map')),
        Node(package='gbplanner', executable='gbplanner_node', name='gbplanner_node', output='screen',
             parameters=[sim, merged(os.path.join(CFG, 'gbplanner_config.yaml'), scene, 'gbplanner.yaml', robot),
                         os.path.join(CFG, 'voxblox_config.yaml'),
                         {'behavior_tree_path': os.path.join(CFG, 'main_tree.xml')}],
             remappings=[('odometry', 'odom'), ('/pointcloud', 'input_pointcloud'), ('pointcloud', 'input_pointcloud')]
             + PLANNER_REMAPS),
        Node(package='pci_general', executable='pci_general_ros_node', name='pci_general_ros_node', output='screen',
             parameters=[sim, merged(os.path.join(CFG, 'pci_config.yaml'), scene, 'pci.yaml', robot)],
             remappings=[('command/trajectory', 'gbp/trajectory'), ('planner_server', 'gbplanner_ros'),
                         ('planner_homing_server', 'gbplanner/homing'), ('odometry', 'odom')] + PLANNER_REMAPS),
        py('follower.py', R.node('follower', {'cmd_topic': f'/{rover}/cmd_vel'})),
    ]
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
