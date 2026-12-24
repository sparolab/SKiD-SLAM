"""Optional RF observer (ROS 2 twin of the ROS 1 observation.launch).

It publishes link diagnostics only: no TF, map, pose, scan, waypoint, cmd_vel,
or transport-control topic.
"""
import os
import tempfile

import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'skid_rf_sim'


def _merge(base, update):
    # Like rosparam load: nested keys are merged, leaves replaced.
    for key, value in update.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value
    return base


def _load(path):
    with open(path, encoding='utf-8') as stream:
        return yaml.safe_load(stream) or {}


def _flag(value):
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory(PACKAGE)
    config = _load(arg('config'))
    model = arg('propagation_model')
    config['propagation_model'] = model
    config['distance_min_m'] = float(arg('distance_min_m'))
    # Sionna is opt-in; its GPU setting cannot enable wall effects.
    if model == 'sionna_rt' and os.environ.get('SKID_SIONNA_BACKEND', ''):
        config['backend'] = os.environ['SKID_SIONNA_BACKEND']
    if model == 'distance_only':
        config['backend'] = 'distance_only'
        config['worker_python'] = '/usr/bin/python3'
    config['scenario'] = arg('scenario')
    solo = arg('solo')
    robot_count = int(arg('robot_count'))
    if solo == '' and robot_count in (1, 2):
        config['active_robot_ids'] = ['robot%d' % (n + 1) for n in range(robot_count)]
    # a team of four (config names robots 1-3): robot4's radio, the same device
    if robot_count == 4:
        _merge(config, _load(os.path.join(share, 'config', 'radio_robot4.yaml')))
        if solo == '':
            config['active_robot_ids'] = ['robot1', 'robot2', 'robot3', 'robot4']
    if solo != '':
        config['active_robot_ids'] = [solo]
    config['worker_script'] = os.path.join(
        get_package_prefix(PACKAGE), 'lib', PACKAGE, 'sionna_rt_worker.py')
    config.setdefault('logging', {})['directory'] = arg('log_dir')
    config['enable_test_controls'] = _flag(arg('enable_test_controls'))
    config['model_poses_topic'] = arg('model_poses_topic')
    config['model_poses_type'] = arg('model_poses_type')

    # A ros__parameters file keeps the plain-YAML types (quoted strings stay
    # strings); nested keys become dotted parameter names.
    params = tempfile.NamedTemporaryFile(
        'w', prefix='skid_rf_sim_', suffix='.yaml', delete=False, encoding='utf-8')
    with params:
        yaml.safe_dump({'/**': {'ros__parameters': config}}, params, sort_keys=True)
    return [Node(package=PACKAGE, executable='sionna_observation_node.py',
                 name='sionna_observation', output='screen',
                 parameters=[params.name])]


def generate_launch_description():
    return LaunchDescription([
        # Default three Scouts is preserved; two means Robot1/2 only.
        DeclareLaunchArgument('robot_count', default_value='3'),
        # one robot only (SKID_SOLO); empty: robot_count
        DeclareLaunchArgument('solo', default_value=''),
        DeclareLaunchArgument('config', default_value=os.path.join(
            get_package_share_directory(PACKAGE), 'config', 'garage.yaml')),
        DeclareLaunchArgument('log_dir', default_value='/tmp/skid_rf_sionna'),
        DeclareLaunchArgument('scenario', default_value='garage'),
        DeclareLaunchArgument('enable_test_controls', default_value='false'),
        DeclareLaunchArgument('propagation_model',
                              default_value=os.environ.get('SKID_RF_MODEL', 'distance_only')),
        DeclareLaunchArgument('distance_min_m', default_value='1.0'),
        # Model poses in the world frame. TFMessage: one transform per model,
        # child_frame_id = model name. Empty topic: the type's default topic
        # (/skid/model_poses, or /gazebo/model_states for gazebo_msgs/msg/ModelStates).
        DeclareLaunchArgument('model_poses_topic', default_value=''),
        DeclareLaunchArgument('model_poses_type', default_value='tf2_msgs/msg/TFMessage'),
        OpaqueFunction(function=_setup),
    ])
