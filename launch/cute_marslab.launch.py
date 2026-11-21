"""CUTE-Planner on MarsLab (ROS 2): GBPlanner (gbplanner3 port, cute_enable) + CUTE height mapping and
heuristic traversability (/travel_map), with the same adapter / elevation map / PCI / follower as
gbplanner_marslab.launch.py. Needs cute_ws (thirdparty/CUTE_planner/ros2_ws) sourced: PLANNER=cute scripts/run.sh. All on sim time."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import sys
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from marslab_odometry import odometry_nodes  # noqa: E402

HERE = os.path.dirname(os.path.realpath(__file__))
CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'cute_ros2'))
NODES = os.path.normpath(os.path.join(HERE, '..', 'nodes'))




def odometry(context):
    # The adapter publishes /odom + TF from ground truth or from the estimator's odometry topic.
    src = LaunchConfiguration('odometry').perform(context)
    sim = {'use_sim_time': True}
    source, nodes = odometry_nodes(src, 'rover', sim)
    adapter = Node(executable='python3', arguments=[os.path.join(NODES, 'marslab_adapter.py')], name='marslab_adapter',
                   output='screen', parameters=[sim, {'odom_source': source}])
    return [adapter] + nodes


def generate_launch_description():
    sim = {'use_sim_time': True}
    odom = '/odom'   # robot odometry from the adapter: GT or the estimator chosen with odometry:=
    py = lambda name, extra=None: Node(executable='python3', arguments=[os.path.join(NODES, name)], name=name[:-3],
                                       parameters=[sim] + ([extra] if extra else []), output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('odometry', default_value='fastlio', description='fastlio | gt | kiss'),
        OpaqueFunction(function=odometry),
        py('elevation_map.py'),
        Node(package='height_mapping', executable='height_mapping_node', name='height_mapping_local', output='screen',
             parameters=[os.path.join(CFG, 'height_mapping.yaml'), sim]),
        Node(package='terrain_travel', executable='heuristic_travel', name='heuristic_travel', output='screen',
             parameters=[sim]),
        Node(package='gbplanner', executable='gbplanner_node', name='gbplanner_node', output='screen',
             parameters=[sim, os.path.join(CFG, 'gbplanner_config.yaml'), os.path.join(CFG, 'voxblox_config.yaml'),
                         {'behavior_tree_path': os.path.join(CFG, 'main_tree.xml')}],
             remappings=[('odometry', odom), ('/pointcloud', '/input_pointcloud'), ('pointcloud', '/input_pointcloud')]),
        Node(package='pci_general', executable='pci_general_ros_node', name='pci_general_ros_node', output='screen',
             parameters=[sim, os.path.join(CFG, 'pci_config.yaml')],
             remappings=[('command/trajectory', '/gbp/trajectory'), ('planner_server', 'gbplanner_ros'),
                         ('planner_homing_server', 'gbplanner/homing'), ('odometry', odom)]),
        py('follower.py'),
    ])
