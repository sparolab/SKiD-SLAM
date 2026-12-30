"""Estimated odometry of one robot (ROS 2): twin of skid_exploration/launch/include/lio_backend.launch (ROS 1).

  ros2 launch skid_exploration lio_backend.launch.py robot:=robot2 sensor:=avia [backend:=fastlio]

backend: the ROS 1 option values. Empty (default) = SKID_R<n>_LIO_BACKEND, else SKID_LIO_BACKEND, else gt.
  fastlio  FAST-LIO (hku-mars/FAST_LIO branch ROS2 cc3c9e8 with patches/fast_lio_ros2.patch),
           config/lio/fastlio_<sensor>.yaml
  kissimu  KISS-IMU online (sparolab/KISS-IMU kiss_imu_ros2, $KISS_IMU_ROOT), configs/sim/<sensor>.yaml
  bievr    (ANYmal C only: robot2, or SKID_R<n>_PLATFORM=anymal_c) BIEVR-LIO (bievr_lio_ros2) with bievr_odom_relay.py
  kissicp  not ported to ROS 2: refused with a message
  gt       not ported to ROS 2: its bridges read Gazebo Classic's model states; refused with a message
Publishes /<robot>/fastlio/odometry (camera_init -> body, scan stamps) and /<robot>/fastlio/gravity through
lio_odom_adapter.py, from the gated streams /<robot>/fastlio/points and /<robot>/fastlio/imu.
The refusals are those of run_scene.sh and load_scene_profile.py, made here because the ROS 2 side has no run script yet.
use_sim_time goes to FAST-LIO and BIEVR-LIO only. The python nodes (KISS-IMU, the adapter, the relay) take every time from a
message's stamp, and rclpy handles a fast /clock (1 kHz in simulation) in python: KISS-IMU, which shares the interpreter with
it, falls behind real time (README.md, Real time).
Every node is `required` in ROS 1: here its exit shuts the launch down.
"""
import os
import re
import subprocess

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

VALUES = ('gt', 'fastlio', 'kissicp', 'kissimu')
SETUP = 'exploration/scripts/setup/setup_odometry_ros2.sh, then build the workspace'


def text(value):
    """A string parameter that stays a string ("off" would become false)."""
    return ParameterValue(value, value_type=str)


def number_of(robot):
    m = re.search(r'(\d+)$', robot)
    return m.group(1) if m else ''


def resolve_backend(robot, backend, platform):
    """The backend's value, with the refusals of the ROS 1 run scripts. Raises RuntimeError."""
    n = number_of(robot)
    key = 'SKID_R%s_LIO_BACKEND' % n
    source = 'backend'
    if not backend:
        # as load_scene_profile.py: bievr is one robot's, never fleet-wide
        if os.environ.get('SKID_LIO_BACKEND') == 'bievr':
            raise RuntimeError('SKID_LIO_BACKEND=bievr; expected one of %s (bievr per robot, for an ANYmal C)' % (VALUES,))
        source = key if os.environ.get(key) else 'SKID_LIO_BACKEND'
        backend = os.environ.get(key) or os.environ.get('SKID_LIO_BACKEND') or 'gt'
    # a robot whose platform is not set: robot2 is the ANYmal, as in run_scene.sh
    kind = platform or os.environ.get('SKID_R%s_PLATFORM' % n) or ('anymal_c' if n == '2' else 'scout')
    if backend == 'fastlio_hf':
        raise RuntimeError('%s=fastlio_hf was removed 2026-12-22 (Holistic Fusion); use fastlio' % source)
    if backend == 'bievr':
        if kind != 'anymal_c':
            raise RuntimeError('%s=bievr: BIEVR-LIO is set up for an ANYmal C only (%s: %s)' % (source, robot, kind))
    elif backend not in VALUES:
        raise RuntimeError('%s=%s: must be gt, fastlio, kissicp or kissimu%s' % (
            source, backend, ' (an ANYmal C also bievr)' if kind == 'anymal_c' else ''))
    if backend == 'kissicp':
        raise RuntimeError('%s=kissicp: KISS-ICP (kiss_odom.py) is not ported to ROS 2; use fastlio%s, or the ROS 1 '
                           'stack' % (source, ' or bievr' if kind == 'anymal_c' else ''))
    if backend == 'gt':
        raise RuntimeError('%s=gt (the default): the ground-truth odometry bridges (gt_odom_bridge.py, '
                           'aerial_gt_odom_bridge) read Gazebo Classic and are not ported to ROS 2; choose an estimator '
                           '(backend:=fastlio)' % source)
    return backend


def executable(package, name, why):
    try:
        path = os.path.join(get_package_prefix(package), 'lib', package, name)
    except PackageNotFoundError:
        path = ''
    if not os.access(path, os.X_OK):
        raise RuntimeError(why)
    return path


def existing(path, why):
    if not os.path.isfile(path):
        raise RuntimeError(why)
    return path


def required(**kw):
    name = kw['name']
    return Node(on_exit=Shutdown(reason='required node %s ended' % name), **kw)


def fastlio_nodes(robot, sensor, sim):
    core = '/%s/lio_core/' % robot
    executable('fast_lio', 'fastlio_mapping', 'fastlio: no FAST-LIO build (package fast_lio); ' + SETUP)
    config = existing(os.path.join(get_package_share_directory('skid_exploration'), 'config', 'lio',
                                   'fastlio_%s.yaml' % sensor),
                      'fastlio: no FAST-LIO config for the %s LiDAR (config/lio/fastlio_%s.yaml)' % (sensor, sensor))
    return [required(
        package='fast_lio', executable='fastlio_mapping', name='fastlio_mapping', namespace=robot + '/lio_core',
        output='log',
        parameters=[config, {'common.lid_topic': text('/%s/fastlio/points' % robot),
                             'common.imu_topic': text('/%s/fastlio/imu' % robot), 'use_sim_time': sim}],
        remappings=[('/Odometry', core + 'odometry'), ('/path', core + 'path'),
                    ('/cloud_registered', core + 'cloud_registered'),
                    ('/cloud_registered_body', core + 'cloud_registered_body'),
                    ('/cloud_effected', core + 'cloud_effected'), ('/Laser_map', core + 'laser_map'),
                    ('/tf', '/%s/internal_tf/fastlio' % robot)])]


def bievr_nodes(robot, sensor, sim):
    core = '/%s/lio_core/' % robot
    node = executable('bievr_lio_ros2', 'process_topics', 'bievr: no BIEVR-LIO node (package bievr_lio_ros2 is skipped '
                      'in a build without BIEVR-LIO; optional: ' + SETUP + ')')
    if re.search(r'libbievr_lio.*not found', subprocess.run(['ldd', node], capture_output=True, text=True).stdout):
        raise RuntimeError('bievr: libbievr_lio.so of process_topics is not found (source the workspace it was built in)')
    share = get_package_share_directory('bievr_lio_ros2')
    config = os.environ.get('SKID_BIEVR_SENSOR_CONFIG') or os.path.join(share, 'config', 'bievr_%s.yaml' % sensor)
    params = os.environ.get('SKID_BIEVR_PARAMS') or os.path.join(share, 'config', 'params.yaml')
    existing(config, 'bievr: no BIEVR-LIO sensor config for the %s LiDAR (%s; SKID_BIEVR_SENSOR_CONFIG names another '
                     'file)' % (sensor, config))
    existing(params, 'bievr: no BIEVR-LIO parameter file at SKID_BIEVR_PARAMS=%s' % params)
    outputs = ('odom', 'bias/acc', 'bias/gyro', 'points/registered', 'points/fine', 'points/coarse', 'points/effective',
               'points/undistorted')
    return [
        required(package='bievr_lio_ros2', executable='process_topics', name='bievr_lio', namespace=robot + '/lio_core',
                 output='log', arguments=['--sensor_config_file', config, '--params_file', params],
                 # reliable queues, as ROS 1's 100000 (patches/bievr_lio_ros2.patch)
                 parameters=[{'use_sim_time': sim, 'lid_queue_size': 200, 'imu_queue_size': 2000}],
                 remappings=[('/bievr_lio_in/points', core + 'points_timed'),
                             ('/bievr_lio_in/imu', '/%s/fastlio/imu' % robot),
                             ('/tf', '/%s/internal_tf/bievr' % robot)] +
                            [('/bievr_lio/' + t, core + 'bievr_lio/' + t) for t in outputs]),
        required(package='skid_exploration', executable='bievr_odom_relay.py', name='bievr_odom_relay',
                 namespace=robot + '/lio_core', output='screen',
                 parameters=[{'robot': text(robot), 'points_topic': text('/%s/fastlio/points' % robot),
                              'timed_points_topic': text(core + 'points_timed'),
                              'imu_topic': text('/%s/fastlio/imu' % robot),
                              'input_topic': text(core + 'bievr_lio/odom'),
                              'output_topic': text(core + 'odometry')}])]


def kissimu_nodes(robot, sensor, _sim):
    root = os.environ.get('KISS_IMU_ROOT') or '/kiss'
    deps = os.environ.get('SKID_KISSIMU_PYTHONPATH') or '/kiss/.pydeps312'
    config = existing(os.path.join(root, 'configs', 'sim', sensor + '.yaml'),
                      'kissimu: no KISS-IMU repository with configs/sim/%s.yaml at KISS_IMU_ROOT=%s' % (sensor, root))
    if not os.path.isdir(deps):
        raise RuntimeError('kissimu: no KISS-IMU python deps at SKID_KISSIMU_PYTHONPATH=%s '
                           '(exploration/docker/kiss_pydeps312.txt)' % deps)
    executable('kiss_imu_ros2', 'kiss_imu_node', 'kissimu: kiss_imu_ros2 is not in the workspace; ' + SETUP)
    params = {'config': text(config), 'warmstart_mode': text(os.environ.get('SKID_KISSIMU_WARMSTART', 'off')),
              'out_dir': text(os.environ.get('SKID_KISSIMU_OUT', '')),
              'points_topic': text('/%s/fastlio/points' % robot), 'imu_topic': text('/%s/fastlio/imu' % robot),
              'odom_topic': text('/%s/lio_core/odometry' % robot), 'publish_tf': False}
    overrides = yaml.safe_load(os.environ.get('SKID_KISSIMU_OVERRIDES', '[]')) or []
    if overrides:  # an empty list has no type in ROS 2: left out, which is the node's default
        params['overrides'] = [str(x) for x in overrides]
    return [required(
        package='kiss_imu_ros2', executable='kiss_imu_node', name='kiss_imu', namespace=robot + '/lio_core', output='log',
        additional_env={'KISS_IMU_ROOT': root, 'PYTHONPATH': deps + ':' + os.environ.get('PYTHONPATH', '')},
        parameters=[params])]


BACKENDS = {'fastlio': fastlio_nodes, 'bievr': bievr_nodes, 'kissimu': kissimu_nodes}


def adapter_node(robot, relevel, tau, log_dir):
    params = {'robot': text(robot), 'input_odometry_topic': text('/%s/lio_core/odometry' % robot),
              'imu_topic': text('/%s/fastlio/imu' % robot), 'points_topic': text('/%s/fastlio/points' % robot),
              'odometry_topic': text('/%s/fastlio/odometry' % robot),
              'gravity_topic': text('/%s/fastlio/gravity' % robot)}
    if relevel == 'on':
        params['relevel_tau_s'] = float(tau)
        if log_dir:
            params['relevel_status_log'] = text('%s/%s_relevel_status.jsonl' % (log_dir, robot))
    return required(package='skid_exploration', executable='lio_odom_adapter.py', name='lio_odom_adapter',
                    namespace=robot + '/fastlio', output='screen', parameters=[params])


def nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    robot, sensor = arg('robot'), arg('sensor')
    if arg('relevel') not in ('on', 'off'):
        raise RuntimeError('relevel must be on or off')
    backend = resolve_backend(robot, arg('backend'), arg('platform'))
    sim = arg('use_sim_time').lower() == 'true'
    return BACKENDS[backend](robot, sensor, sim) + [
        adapter_node(robot, arg('relevel'), arg('relevel_tau_s'), arg('log_dir'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot'),
        DeclareLaunchArgument('sensor', description='os1 | avia | mid360'),
        DeclareLaunchArgument('backend', default_value='', description='fastlio | kissimu | bievr (ANYmal C); empty = '
                              'SKID_R<n>_LIO_BACKEND, SKID_LIO_BACKEND, gt; gt and kissicp are not ported'),
        DeclareLaunchArgument('platform', default_value='', description='empty = SKID_R<n>_PLATFORM'),
        # relevel=on (SKID_R2_RELEVEL): lio_odom_adapter re-levels the pose with the accelerometer over relevel_tau_s
        DeclareLaunchArgument('relevel', default_value='off'),
        DeclareLaunchArgument('relevel_tau_s', default_value='20.0'),
        DeclareLaunchArgument('log_dir', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=nodes),
    ])
