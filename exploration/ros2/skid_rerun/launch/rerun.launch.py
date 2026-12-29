"""SKID_RERUN=true: the live Rerun visualizer (display only; README.md). ROS 2 twin of the ROS 1 rerun.launch.

The same environment defaults, and the arguments robot_count, log_dir, scene_mesh and scene_pose. In ROS 1 the scene's own
launch file gives the last two; ROS 2 has no such file, so here they default to 'auto': an AEDE scene's mesh from the
vehicle_simulator package and its pose, by the name in the argument scenario, resolved when the launch runs; an empty
scene_mesh means no scene mesh, as in ROS 1. Simulated time: set use_sim_time from the including launch file
(SetParameter(name='use_sim_time', value=True)).
"""
import os
import tempfile

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'skid_rerun'
ROBOTS = ['robot1', 'robot2', 'robot3', 'robot4']
AEDE_SCENES = ('campus', 'tunnel', 'indoor')
SCENE_POSES = {'campus': [0.0, 0.0, 1.0], 'tunnel': [-22.0, 92.5, 0.0]}


def _package_share(package):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        return get_package_share_directory(package)
    except PackageNotFoundError:
        return None


def default_scene_mesh(scenario, environ, package_share=_package_share):
    """SKID_RERUN_SCENE_MESH, else the AEDE scene's mesh in vehicle_simulator (campus, tunnel, indoor), else ''."""
    if 'SKID_RERUN_SCENE_MESH' in environ:
        return environ['SKID_RERUN_SCENE_MESH']
    if scenario not in AEDE_SCENES:
        return ''
    share = package_share('vehicle_simulator')
    if share is None:
        return ''
    return os.path.join(share, 'mesh', scenario, 'meshes', scenario + '.dae')


def default_scene_pose(scenario):
    return list(SCENE_POSES.get(scenario, [0.0, 0.0, 0.0]))


def traversability(n, environ):
    """What robot n's chase view colours: cute (CUTE's travel map), art (ART Planner's map), occupancy (a drone
    with GBPlanner: its mapped surface) or none."""
    get = environ.get
    if get('SKID_R%d_PLANNER' % n, get('SKID_PLANNER', 'tare')) == 'cute':
        return 'cute'
    if get('SKID_R%d_NAV' % n, get('SKID_NAV', 'default')) == 'art':
        return 'art'
    if get('SKID_R%d_PLATFORM' % n, 'scout') == 'drone' and get('SKID_R%d_PLANNER' % n, '') == 'gbplanner':
        return 'occupancy'
    return 'none'


def logger_parameters(scenario, robot_count, log_dir, scene_mesh, scene_pose, environ):
    """The node's parameters (ROS 1 rerun.launch's <param>/<rosparam>; ~a/b is a.b)."""
    robot_count = int(robot_count)
    get = environ.get
    params = {
        'robots': ROBOTS[:robot_count],
        'run_dir': log_dir,
        'recording': (log_dir + '/skid.rrd') if log_dir else '',
        # a viewer to stream to, e.g. rerun+http://127.0.0.1:9876/proxy (empty: the recording only)
        'connect': get('SKID_RERUN_CONNECT', ''),
        # run_scene.sh STOP (s of simulated time; 0 = none): the recording's end marker is logged there
        'stop_s': float(get('STOP', '0')),
        'map_update_topic': '/%s/skid/map_updates',
        # the Team map is placed by this robot's own merge state (/<robot>/skid/map_merge/state)
        'team_estimate': get('SKID_RERUN_TEAM_ESTIMATE', 'robot1'),
        # columns: Team map | robot maps | chase views; tabs: Team map and robot maps as tabs
        'layout': get('SKID_RERUN_LAYOUT', 'columns'),
        'mesh_cache': get('SKID_RERUN_CACHE', '/skidpp_outputs/rerun_cache'),
        'scene_mesh': scene_mesh,
        'scene_pose': [float(v) for v in scene_pose],
        # chase cameras: [behind, above, looks ahead of] the robot, m
        'chase.ground': [5.0, 3.5, 2.0],
        'chase.drone': [7.0, 5.0, 2.0],
    }
    # robot1-3 always (as ROS 1), robot4 with a team of four
    for n in (1, 2, 3):
        params['platforms.robot%d' % n] = get('SKID_R%d_PLATFORM' % n, 'scout')
    if robot_count >= 4:
        if 'SKID_R4_PLATFORM' not in environ:  # ROS 1: $(env SKID_R4_PLATFORM), required
            raise RuntimeError('robot_count >= 4 needs SKID_R4_PLATFORM')
        params['platforms.robot4'] = environ['SKID_R4_PLATFORM']
    for n in (1, 2, 3, 4)[:4 if robot_count >= 4 else 3]:
        params['traversability.robot%d' % n] = traversability(n, environ)
    return params


def nested(params):
    """Dotted names as nested maps, the usual form of a parameter file ({'chase.ground': v} -> chase: ground: v)."""
    out = {}
    for name, value in params.items():
        level = out
        keys = name.split('.')
        for key in keys[:-1]:
            level = level.setdefault(key, {})
        level[keys[-1]] = value
    return out


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    scenario = arg('scenario')
    scene_mesh = arg('scene_mesh')
    if scene_mesh == 'auto':
        scene_mesh = default_scene_mesh(scenario, os.environ)
    scene_pose = arg('scene_pose')
    scene_pose = default_scene_pose(scenario) if scene_pose == 'auto' else yaml.safe_load(scene_pose)
    params = logger_parameters(scenario, arg('robot_count'), arg('log_dir'), scene_mesh, scene_pose, os.environ)
    # a ros__parameters file keeps the types (an empty string stays a string)
    stream = tempfile.NamedTemporaryFile('w', prefix='skid_rerun_', suffix='.yaml', delete=False,
                                         encoding='utf-8')
    with stream:
        yaml.safe_dump({'/**': {'ros__parameters': nested(params)}}, stream, sort_keys=True)
    # the interpreter with rerun-sdk (ROS 1: launch-prefix $(optenv SKID_RERUN_PYTHON /opt/skid_rerun/bin/python))
    python = os.environ.get('SKID_RERUN_PYTHON', '/opt/skid_rerun/bin/python')
    return [Node(package=PACKAGE, executable='skid_rerun_logger.py', name='skid_rerun_logger',
                 output='screen', prefix=python or None, parameters=[stream.name])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario'),
        DeclareLaunchArgument('robot_count', default_value='3'),
        DeclareLaunchArgument('log_dir', default_value=''),
        # the Gazebo scene mesh of the chase views and where the world puts it (AEDE scenes; others: none)
        DeclareLaunchArgument('scene_mesh', default_value='auto',
                              description="'auto': $SKID_RERUN_SCENE_MESH, else the AEDE scene's mesh; '': none"),
        DeclareLaunchArgument('scene_pose', default_value='auto',
                              description="'auto': the scenario's pose; else '[x, y, z]'"),
        OpaqueFunction(function=_setup),
    ])
