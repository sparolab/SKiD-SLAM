"""CUTE-Planner on MARE (one rover, run in $JAZZY_CT on rmw_zenoh, scripts/explore.sh): SOLiD's FAST-LIO SLAM
(odometry_mare.launch.py), envs/common/nodes/planner_adapter.py, the elevation map, CUTE height mapping and heuristic travel map,
GBPlanner (cute_enable) and PCI from envs/unreal/mare/config/cute_ros2 (scaled to Leo_Raph), the pure-pursuit follower and
cmd_limit.py, all in the namespace explore with its own TF tree (explore/tf: world -> rover_base -> rover_lidar),
so nothing clashes with GNC (/odom, /tf odom -> base_link). rover:=rover2 (FLEET > 1) runs the same stack for that
rover in rover2_explore, on its GNC topics (/rover2/...) and its odometry (/rover2/fastlio/odometry). The elevation map, travel_fill and follower are the environment-independent nodes in
envs/common/nodes. odometry:=solid (default) | fastlio | gt."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch.actions import GroupAction

HERE = os.path.dirname(os.path.realpath(__file__))
CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'cute_ros2'))
NODES = os.path.normpath(os.path.join(HERE, '..', 'nodes'))
SHARED = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'common', 'nodes'))
REMAPS = [('/robot_status', 'robot_status'), ('/gbplanner_path', 'gbplanner_path'),
          ('/pci_general/path_following', 'pci_general/path_following'),
          ('/height_mapping/local/map', 'height_mapping/local/map')]
# odometry -> (odom_source, correction_source) of common/nodes/planner_adapter.py. solid: FAST-LIO at its 10 Hz with SOLiD's latest
# loop-closing correction (solid_node's own odometry stalls during loop checks).
SOURCES = {'solid': ('fastlio/odometry', 'solid/odometry'), 'fastlio': ('fastlio/odometry', ''), 'gt': ('gt', '')}


def stack(context):
    sim = {'use_sim_time': True}
    rover = LaunchConfiguration('rover').perform(context)
    gnc = '/' + rover if rover else ''         # the rover's GNC topics and odometry namespace
    src, corr = SOURCES[LaunchConfiguration('odometry').perform(context)]
    src = src if src == 'gt' else gnc + '/' + src
    corr = gnc + '/' + corr if corr else ''
    py = lambda d, name, extra=None, remaps=None: Node(
        executable='python3', arguments=[os.path.join(d, name)], name=name[:-3], output='screen',
        parameters=[sim] + ([extra] if extra else []), remappings=remaps or [])
    nodes = [
        py(SHARED, 'planner_adapter.py', {'odom_source': src, 'correction_source': corr,
                                         'gt_topic': gnc + '/odom', 'cloud_topic': gnc + '/lidar/points',
                                         # the lidar follows Navcam_Center: 20 deg nose-down (GNC /tf_static)
                                         'lidar_xyz': [0.185, 0.0, 0.465], 'lidar_quat': [0.0, 0.17364818, 0.0, 0.98480775]}),
        py(SHARED, 'elevation_map.py', {'res': 0.2, 'half_size': 20.0, 'footprint_radius': 0.35, 'base_height': 0.09}),
        Node(package='height_mapping', executable='height_mapping_node', name='height_mapping_local', output='screen',
             parameters=[os.path.join(CFG, 'height_mapping.yaml'), sim], remappings=REMAPS),
        Node(package='terrain_travel', executable='heuristic_travel', name='heuristic_travel', output='screen',
             parameters=[sim, os.path.join(CFG, 'heuristic_travel.yaml')],
             remappings=REMAPS + [('/travel_map', 'travel_map_raw'), ('travel_map', 'travel_map_raw')]),
        py(SHARED, 'travel_fill.py', {'radius': 0.5}),
        Node(package='gbplanner', executable='gbplanner_node', name='gbplanner_node', output='screen',
             prefix=LaunchConfiguration('gbplanner_prefix'),
             parameters=[sim, os.path.join(CFG, 'gbplanner_config.yaml'), os.path.join(CFG, 'voxblox_config.yaml'),
                         {'behavior_tree_path': os.path.join(CFG, 'main_tree.xml')}],
             remappings=[('odometry', 'odom'), ('/pointcloud', 'input_pointcloud'), ('pointcloud', 'input_pointcloud'),
                         ('/travel_map', 'travel_map')] + REMAPS),
        Node(package='pci_general', executable='pci_general_ros_node', name='pci_general_ros_node', output='screen',
             parameters=[sim, os.path.join(CFG, 'pci_config.yaml')],
             remappings=[('command/trajectory', 'gbp/trajectory'), ('planner_server', 'gbplanner_ros'),
                         ('planner_homing_server', 'gbplanner/homing'), ('odometry', 'odom')] + REMAPS),
        # Leo_Raph is skid-steered: the continuous pure-pursuit law, slow, short lookahead; cmd_limit ramps it.
        py(SHARED, 'follower.py', {'cmd_topic': 'cmd_vel_raw', 'discrete_steer': False, 'v': 0.25, 'w': 0.3,
                                   'lookahead': 0.8, 'turn_in_place_rad': 0.8}),
        py(SHARED, 'cmd_limit.py', {'cmd_topic': gnc + '/cmd_vel'}),
    ]
    ns = rover + '_explore' if rover else 'explore'
    return [GroupAction([PushRosNamespace(ns), SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static')] + nodes)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gbplanner_prefix', default_value='',
                              description='e.g. "gdb -batch -ex run -ex bt --args" to debug the planner'),
        DeclareLaunchArgument("odometry", default_value="fastlio", description="fastlio | solid | gt"),
        DeclareLaunchArgument('rover', default_value='', description='empty: the level rover; rover2, ...: FLEET'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, 'odometry_mare.launch.py')),
                                 launch_arguments={'rover': LaunchConfiguration('rover')}.items(),
                                 condition=UnlessCondition(PythonExpression(["'", LaunchConfiguration('odometry'), "' == 'gt'"]))),
        OpaqueFunction(function=stack),
    ])
