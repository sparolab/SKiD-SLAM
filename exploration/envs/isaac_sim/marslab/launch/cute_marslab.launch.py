"""CUTE-Planner on MarsLab (ROS 2): GBPlanner (gbplanner3 port, cute_enable) + CUTE height mapping and
heuristic traversability (/travel_map), with the same adapter / elevation map / PCI / follower as
gbplanner_marslab.launch.py (rover:= / ns:= as there, so several stacks can run side by side). Needs cute_ws (../../../thirdparty/CUTE_planner/ros2_ws) sourced: PLANNER=cute scripts/run.sh. All on sim time."""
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
CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'cute_ros2'))
NODES = os.path.normpath(os.path.join(HERE, '..', 'nodes'))
# Environment-independent nodes shared with the other environments (envs/common/nodes).
COMMON = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'common', 'nodes'))
COMMON_NODES = ('elevation_map.py', 'follower.py', 'travel_fill.py')




# Absolute names inside CUTE / GBPlanner / PCI, kept per stack (as in gbplanner_marslab.launch.py).
PLANNER_REMAPS = [('/robot_status', 'robot_status'), ('/gbplanner_path', 'gbplanner_path'),
                  ('/pci_general/path_following', 'pci_general/path_following'),
                  ('/height_mapping/local/map', 'height_mapping/local/map'), ('/travel_map', 'travel_map')]


def travel_nodes(context, sim, scene, robot):
    """travel_map for CUTE: heuristic (CUTE's slope / roughness / step height) or gsat (nodes/gsat_travel.py)."""
    travel = LaunchConfiguration('travel').perform(context)
    heur_cfg = merged(os.path.join(CFG, 'heuristic_travel.yaml'), scene, 'heuristic_travel.yaml', robot)
    # Both write travel_map_raw; nodes/travel_fill.py fills the never-seen cells under the rover -> travel_map.
    raw = [r for r in PLANNER_REMAPS if r[0] != '/travel_map'] + [('/travel_map', 'travel_map_raw'),
                                                                   ('travel_map', 'travel_map_raw')]
    fill = Node(executable='python3', arguments=[os.path.join(COMMON, 'travel_fill.py')], name='travel_fill',
                parameters=[sim, Robot(ENV, robot).node('travel_fill')], output='screen')
    if travel == 'heuristic':
        return [Node(package='terrain_travel', executable='heuristic_travel', name='heuristic_travel', output='screen',
                     parameters=[sim, heur_cfg], remappings=raw), fill]
    if travel != 'gsat':
        raise RuntimeError(f"travel must be heuristic or gsat, got '{travel}'")
    # GSAT where it has seen the terrain (kept in a world grid), CUTE's heuristic elsewhere.
    heur = [r for r in PLANNER_REMAPS if r[0] != '/travel_map'] + [('/travel_map', 'travel_map_heuristic')]
    return [
        Node(package='terrain_travel', executable='heuristic_travel', name='heuristic_travel', output='screen',
             parameters=[sim, heur_cfg], remappings=heur),
        Node(executable='python3', arguments=[os.path.join(NODES, 'gsat_cloud.py')], name='gsat_cloud',
             parameters=[sim], output='screen'),
        # PyTorch lives in its own venv (scripts/setup.sh, GSAT=1); the checkpoint comes from GSAT's train.py.
        Node(executable=LaunchConfiguration('gsat_python').perform(context),
             arguments=[os.path.join(NODES, 'gsat_travel.py')], name='gsat_travel', output='screen',
             parameters=[sim, merged(os.path.join(CFG, '..', 'gsat', 'gsat_travel.yaml'), scene, 'gsat_travel.yaml', robot),
                         {'checkpoint': gsat_checkpoint(context, scene),
                               'base_topic': 'travel_map_heuristic'}],
             remappings=raw),
        fill,
    ]


def gsat_checkpoint(context, scene):
    """gsat_checkpoint, or by default the scene's own model: a freshly trained one in runs/gsat/marslab_<scene>.pth, else
    the shipped one in config/gsat/marslab_<scene>.pth; Main Crater's when the scene has none."""
    ck = LaunchConfiguration('gsat_checkpoint').perform(context)
    if ck:
        return ck
    for s in (scene, 'main_crater'):
        for d in ('runs/gsat', 'config/gsat'):
            ck = os.path.normpath(os.path.join(HERE, '..', d, f'marslab_{s}.pth'))
            if os.path.isfile(ck):
                return ck
    return ck


def stack(context):
    # The adapter publishes odom + TF from ground truth or from the estimator's odometry topic.
    src = LaunchConfiguration('odometry').perform(context)
    rover = LaunchConfiguration('rover').perform(context)
    ns = LaunchConfiguration('ns').perform(context)
    scene = LaunchConfiguration('scene').perform(context)
    robot = LaunchConfiguration('robot').perform(context)
    R = Robot(ENV, robot)   # config/robots/<robot>.yaml
    sim = {'use_sim_time': True}
    py = lambda name, extra=None: Node(executable='python3', arguments=[os.path.join(COMMON if name in COMMON_NODES else NODES, name)], name=name[:-3],
                                       parameters=[sim] + ([extra] if extra else []), output='screen')
    source, odom_nodes = odometry_nodes(src, rover, sim, scene, robot)
    nodes = [py('marslab_adapter.py', R.node('marslab_adapter', {'rover': rover, 'odom_source': source}))] + odom_nodes + [
        py('elevation_map.py', R.node('elevation_map')),
        Node(package='height_mapping', executable='height_mapping_node', name='height_mapping_local', output='screen',
             parameters=[merged(os.path.join(CFG, 'height_mapping.yaml'), scene, 'height_mapping.yaml', robot), sim],
             remappings=PLANNER_REMAPS),
    ] + travel_nodes(context, sim, scene, robot) + [
        Node(package='gbplanner', executable='gbplanner_node', name='gbplanner_node', output='screen',
             parameters=[sim, merged(os.path.join(CFG, 'gbplanner_config.yaml'), scene, 'cute.yaml', robot),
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
        DeclareLaunchArgument('travel', default_value='heuristic', description='travel map: heuristic | gsat'),
        DeclareLaunchArgument('gsat_checkpoint', default_value='',
                              description='GSAT model; default runs/gsat/ or config/gsat/marslab_<scene>.pth, else main_crater'),
        DeclareLaunchArgument('gsat_python', default_value='/ws/exploration/envs/isaac_sim/marslab/gsat_venv/bin/python3'),
        OpaqueFunction(function=stack),
    ])
