"""CUTE-Planner on MARE (one rover, run in $JAZZY_CT on rmw_zenoh, scripts/explore.sh): SOLiD's FAST-LIO SLAM
(odometry_mare.launch.py), sharp/fleet/nodes/planner_adapter.py, the elevation map, CUTE height mapping and heuristic travel map,
GBPlanner (cute_enable) and PCI from envs/unreal/mare/config/cute_ros2 (scaled to Leo_Raph), the pure-pursuit follower and
cmd_limit.py, all in the namespace explore with its own TF tree (explore/tf: world -> rover_base -> rover_lidar),
so nothing clashes with GNC (/odom, /tf odom -> base_link). rover:=rover2 (FLEET > 1) runs the same stack for that
rover in rover2_explore, on its GNC topics (/rover2/...) and its odometry (/rover2/fastlio/odometry). The elevation map, travel_fill and follower are the environment-independent nodes in
sharp/fleet/nodes. odometry:=solid (default) | fastlio | gt."""
import os
import sys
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
SHARED = os.path.normpath(os.path.join(HERE, '..', '..', '..', '..', 'sharp', 'fleet', 'nodes'))
ENV = os.path.normpath(os.path.join(HERE, '..'))
sys.path.insert(0, os.path.normpath(os.path.join(ENV, '..', '..', '..', 'sharp', 'fleet')))
from config import Robot, run_options  # noqa: E402
REMAPS = [('/robot_status', 'robot_status'), ('/gbplanner_path', 'gbplanner_path'),
          ('/pci_general/path_following', 'pci_general/path_following'),
          ('/height_mapping/local/map', 'height_mapping/local/map')]
# odometry -> (odom_source, correction_source) of sharp/fleet/nodes/planner_adapter.py. solid: FAST-LIO at its 10 Hz with SOLiD's latest
# loop-closing correction (solid_node's own odometry stalls during loop checks).
SOURCES = {'solid': ('fastlio/odometry', 'solid/odometry'), 'fastlio': ('fastlio/odometry', ''), 'gt': ('gt', '')}


def stack(context):
    sim = {'use_sim_time': True}
    R = Robot(ENV, LaunchConfiguration('robot').perform(context))   # config/robots/<robot>.yaml
    rover = LaunchConfiguration('rover').perform(context)
    gnc = '/' + rover if rover else ''         # the rover's GNC topics and odometry namespace
    src, corr = SOURCES[LaunchConfiguration('odometry').perform(context)]
    src = src if src == 'gt' else gnc + '/' + src
    corr = gnc + '/' + corr if corr else ''
    n = LaunchConfiguration('mapping_nice').perform(context)
    low = 'nice -n ' + n if n != '0' else ''       # maps and planner: they may lag, FAST-LIO and the follower not
    py = lambda d, name, extra=None, remaps=None, prefix='': Node(
        executable='python3', arguments=[os.path.join(d, name)], name=name[:-3], output='screen', prefix=prefix,
        parameters=[sim] + ([extra] if extra else []), remappings=remaps or [])
    nodes = [
        py(SHARED, 'planner_adapter.py', R.node('planner_adapter', {'odom_source': src, 'correction_source': corr,
                                         'gt_topic': gnc + '/odom', 'cloud_topic': gnc + '/lidar/points'})),
        py(SHARED, 'elevation_map.py', R.node('elevation_map'), prefix=low),
        Node(package='height_mapping', executable='height_mapping_node', name='height_mapping_local', output='screen', prefix=low,
             parameters=[R.file('cute_ros2/height_mapping.yaml'), sim], remappings=REMAPS),
        Node(package='terrain_travel', executable='heuristic_travel', name='heuristic_travel', output='screen', prefix=low,
             parameters=[sim, R.file('cute_ros2/heuristic_travel.yaml')],
             remappings=REMAPS + [('/travel_map', 'travel_map_raw'), ('travel_map', 'travel_map_raw')]),
        py(SHARED, 'travel_fill.py', R.node('travel_fill'), prefix=low),
        Node(package='gbplanner', executable='gbplanner_node', name='gbplanner_node', output='screen',
             prefix=[low + ' ', LaunchConfiguration('gbplanner_prefix')],
             parameters=[sim, R.file('cute_ros2/gbplanner_config.yaml'), R.file('cute_ros2/voxblox_config.yaml'),
                         {'behavior_tree_path': os.path.join(CFG, 'main_tree.xml')},
                         # planner:=gbplanner runs the same planner with CUTE off (plain GBPlanner3, for comparisons)
                         {'PlanningParams.cute_enable': LaunchConfiguration('planner').perform(context) == 'cute'}],
             remappings=[('odometry', 'odom'), ('/pointcloud', 'input_pointcloud'), ('pointcloud', 'input_pointcloud'),
                         ('/travel_map', 'travel_map')] + REMAPS),
        Node(package='pci_general', executable='pci_general_ros_node', name='pci_general_ros_node', output='screen',
             parameters=[sim, R.file('cute_ros2/pci_config.yaml')],
             remappings=[('command/trajectory', 'gbp/trajectory'), ('planner_server', 'gbplanner_ros'),
                         ('planner_homing_server', 'gbplanner/homing'), ('odometry', 'odom')] + REMAPS),
        # Leo_Raph is skid-steered: the continuous pure-pursuit law, slow, short lookahead; cmd_limit ramps it.
        py(SHARED, 'follower.py', R.node('follower', {'cmd_topic': 'cmd_vel_raw'})),
        py(SHARED, 'cmd_limit.py', R.node('cmd_limit', {'cmd_topic': gnc + '/cmd_vel'})),
    ]
    ns = rover + '_explore' if rover else 'explore'
    get = lambda name: LaunchConfiguration(name).perform(context)
    role, rocks = get('role'), get('rocks')
    if role not in ('explore', 'inspect', 'route'):
        raise RuntimeError('role must be explore, inspect or route, not %r' % role)
    if role == 'route':        # a recorded route needs neither maps nor a planner
        nodes = [nodes[0]] + nodes[-2:] + [py(SHARED, 'drive_route.py', {'file': get('route')})]
    if role == 'inspect':      # walks to view points: goto.py sends the paths, not GBPlanner and PCI
        nodes = [n for n in nodes if n.node_package not in ('gbplanner', 'pci_general')]
        nodes.append(py(SHARED, 'goto.py', R.node('goto')))
    if role == 'inspect' and rover:      # robot 1 as inspector gets its goals from outside (tools/goto_check.py)
        odom, est = get('skid_odom'), 'est_base_xyz'
        nodes.append(py(SHARED, 'rock_alloc.py', R.node('rock_alloc', {
            'rover': '/explore', 'mates': get('mates'), 'fusion': 'robot%d' % (int(rover[5:]) - 1), 'rover_fusion': 'robot0',
            'skid_odom': odom, 'log': get('alloc_log'), 'mission_s': float(get('mission_s')), 'method': get('alloc_method'),
            'base_in_est': R.node('planner_adapter').get(est, [0.0, 0.0, 0.0]),
            'rover_base_in_est': Robot(ENV, get('lead')).node('planner_adapter').get(est, [0.0, 0.0, 0.0])}),
            remaps=[(odom, gnc + '/' + odom), ('/explore/' + odom, '/' + odom)]))      # the odometry runs outside the stack's namespace
    if rocks:
        lidar = {k: v for k, v in R.node('planner_adapter').items() if k in ('lidar_xyz', 'lidar_quat')}
        nodes.append(py(SHARED, 'rock_map.py', R.node('rock_map', {
            **lidar, 'save': rocks, 'team': get('team'), 'fusion': 'robot%d' % (int(rover[5:]) - 1 if rover else 0)}), prefix=low))
    return [GroupAction([PushRosNamespace(ns), SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static')] + nodes)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gbplanner_prefix', default_value='',
                              description='e.g. "gdb -batch -ex run -ex bt --args" to debug the planner'),
        DeclareLaunchArgument('mapping_nice', default_value='0', description='nice level of the maps and the planner (fleets on one machine)'),
        DeclareLaunchArgument('robot', default_value=str(run_options(ENV)['robot']), description='config/robots/<robot>.yaml'),
        DeclareLaunchArgument('planner', default_value='cute', description='cute | gbplanner (CUTE off)'),
        DeclareLaunchArgument("odometry", default_value="fastlio", description="fastlio | solid | gt"),
        DeclareLaunchArgument('rover', default_value='', description='empty: the level rover; rover2, ...: FLEET'),
        DeclareLaunchArgument('role', default_value='explore', description='explore | inspect: goto.py and rock_alloc.py instead of GBPlanner and PCI | route: drive the recorded route'),
        DeclareLaunchArgument('route', default_value='', description='role route: file of nodes/drive_route.py'),
        DeclareLaunchArgument('alloc_method', default_value='outline', description='role inspect: outline | distance | nearest | none'),
        DeclareLaunchArgument('mission_s', default_value='0', description='role inspect: length of the mission [s], 0: open end'),
        DeclareLaunchArgument('rocks', default_value='', description='file for the map of rocks (rock_map.py); empty: off'),
        DeclareLaunchArgument('team', default_value='', description='robot=odometry topic of every robot in the map fusion: they are no rocks (rock_map.py)'),
        DeclareLaunchArgument('lead', default_value='leo_raph', description='role inspect: the robot file of robot 1, which explores'),
        DeclareLaunchArgument('mates', default_value='', description='role inspect: the namespaces of the others, comma-separated'),
        DeclareLaunchArgument('skid_odom', default_value='solid/odometry', description='role inspect: the odometry the map fusion reads'),
        DeclareLaunchArgument('alloc_log', default_value='', description='role inspect: JSON lines of the allocation'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, 'odometry_mare.launch.py')),
                                 launch_arguments={'rover': LaunchConfiguration('rover'), 'robot': LaunchConfiguration('robot')}.items(),
                                 condition=UnlessCondition(PythonExpression(["'", LaunchConfiguration('odometry'), "' == 'gt'"]))),
        OpaqueFunction(function=stack),
    ])
