"""robot.launch + include/lio_backend.launch with SKID_R2_LIO_BACKEND=bievr (BIEVR-LIO for the ANYmal): the node
replaces FAST-LIO, reads the gated IMU and the relay's timed cloud, the relay gives the backend output every other
backend gives, and the other values get nothing of it. Loaded with roslaunch's XML loader (nothing is started); the
node does not have to be built for this (the package bievr_lio_ros1 is on the path also when its build is skipped).

    python3 -m pytest -p no:cacheprovider exploration/envs/common/ros1/skid_exploration/test/test_robot_launch_bievr.py
"""
import importlib.util
import os
import sys

import pytest

sys.dont_write_bytecode = True
_PATH = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'test_robot_launch_lio_backend.py')
_spec = importlib.util.spec_from_file_location('test_robot_launch_lio_backend', _PATH)
base = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(base)

BIEVR = base._package('bievr_lio_ros1')
pytestmark = [base.pytestmark,
              pytest.mark.skipif(BIEVR is None, reason='bievr_lio_ros1 is not on ROS_PACKAGE_PATH (source the workspace)')]
base.ENV_KEYS = base.ENV_KEYS + ('SKID_BIEVR_SENSOR_CONFIG', 'SKID_BIEVR_PARAMS')
BIEVR_TYPES = {'process_topics', 'bievr_odom_relay.py'}
OTHERS = {'fastlio_mapping', 'kiss_odom.py', 'kiss_imu_node.py'}


def load_bievr(env=None):
    e = {'SKID_R2_LIO_BACKEND': 'bievr'}
    e.update(env or {})
    return base.load('robot2', e)


def args_of(node):
    a = node.args.split()
    return dict(zip(a[0::2], a[1::2]))


def test_bievr_replaces_fastlio_and_feeds_the_same_adapter():
    x = load_bievr()
    types = x.types()
    assert BIEVR_TYPES <= types
    assert not types & base.GT_TYPES and not types & OTHERS
    assert 'fastlio_cloud_filter' in types and 'fastlio_gravity_adapter' in types and 'plio_dense_cloud.py' in types
    assert x.param('fastlio_gravity_adapter/input_odometry_is_gt') is False
    assert x.param('fastlio_gravity_adapter/input_gravity_is_gt') is False
    adapter = x.node('/fastlio', 'lio_odom_adapter')
    assert adapter is not None and adapter.required
    assert x.param('fastlio/lio_odom_adapter/input_odometry_topic') == '/robot2/lio_core/odometry'
    assert x.param('fastlio/lio_odom_adapter/odometry_topic') == '/robot2/fastlio/odometry'
    assert x.param('fastlio/lio_odom_adapter/gravity_topic') == '/robot2/fastlio/gravity'
    assert x.param('fastlio/lio_odom_adapter/imu_topic') == '/robot2/fastlio/imu'
    assert x.param('fastlio/lio_odom_adapter/points_topic') == '/robot2/fastlio/points'


def test_bievr_node_reads_the_gated_imu_and_the_timed_cloud_and_keeps_tf_private():
    x = load_bievr()
    n = x.node('/lio_core', 'bievr_lio')
    assert n is not None and n.required and n.package == 'bievr_lio_ros1' and n.type == 'process_topics'
    assert n.output == 'log'
    remaps = dict(n.remap_args)
    outputs = ('odom', 'bias/acc', 'bias/gyro', 'points/registered', 'points/fine', 'points/coarse',
               'points/effective', 'points/undistorted')      # every topic process_topics advertises (absolute names)
    expected = {'/bievr_lio_in/points': '/robot2/lio_core/points_timed',
                '/bievr_lio_in/imu': '/robot2/fastlio/imu',
                '/tf': '/robot2/internal_tf/bievr'}
    expected.update({'/bievr_lio/' + t: '/robot2/lio_core/bievr_lio/' + t for t in outputs})
    assert remaps == expected
    # the relay reads exactly the remapped odometry
    assert x.param('lio_core/bievr_odom_relay/input_topic') == remaps['/bievr_lio/odom']
    a = args_of(n)
    assert set(a) == {'--sensor_config_file', '--params_file'}
    assert a['--sensor_config_file'] == os.path.join(BIEVR, 'config', 'bievr_avia.yaml')
    assert a['--params_file'] == os.path.join(BIEVR, 'config', 'params.yaml')
    assert os.path.isfile(a['--sensor_config_file']) and os.path.isfile(a['--params_file'])


def test_the_shipped_configs_match_the_launch_and_the_sensor_frame():
    yaml = pytest.importorskip('yaml')
    sensor = yaml.safe_load(open(os.path.join(BIEVR, 'config', 'bievr_avia.yaml')))
    # the placeholders the launch remaps; the IMU sits on the LiDAR link
    assert sensor['topics'] == {'pointcloud': '/bievr_lio_in/points', 'imu': '/bievr_lio_in/imu'}
    assert sensor['calibration']['translation'] == [0.0, 0.0, 0.0]
    assert sensor['calibration']['rotation'] == [1, 0, 0, 0, 1, 0, 0, 0, 1]
    assert sensor['lidar']['min_range_m'] == 0.5
    params = yaml.safe_load(open(os.path.join(BIEVR, 'config', 'params.yaml')))
    assert params['max_num_threads'] == 2 and params['debug']['dashboard'] is False
    assert params['debug']['trajectory_path'] == ''
    assert params['imu']['t_init'] == 0.2          # the relay's start window (window_s default)


def test_bievr_config_files_come_from_the_environment():
    x = load_bievr({'SKID_BIEVR_SENSOR_CONFIG': '/work/bievr_avia_tuned.yaml', 'SKID_BIEVR_PARAMS': '/work/p.yaml'})
    a = args_of(x.node('/lio_core', 'bievr_lio'))
    assert a == {'--sensor_config_file': '/work/bievr_avia_tuned.yaml', '--params_file': '/work/p.yaml'}


def test_relay_is_required_and_writes_the_backend_output():
    x = load_bievr()
    r = x.node('/lio_core', 'bievr_odom_relay')
    assert r is not None and r.required and r.package == 'skid_exploration' and r.type == 'bievr_odom_relay.py'
    assert r.output == 'screen'                      # its EVENT lines reach launch.log
    p = 'lio_core/bievr_odom_relay/'
    assert x.param(p + 'robot') == 'robot2'
    assert x.param(p + 'points_topic') == '/robot2/fastlio/points'
    assert x.param(p + 'timed_points_topic') == '/robot2/lio_core/points_timed'
    assert x.param(p + 'imu_topic') == '/robot2/fastlio/imu'
    assert x.param(p + 'input_topic') == '/robot2/lio_core/bievr_lio/odom'
    assert x.param(p + 'output_topic') == '/robot2/lio_core/odometry'      # the ONE backend output topic
    relay_params = {k for k in x.params if '/bievr_odom_relay/' in k}
    assert len(relay_params) == 6                    # the start check keeps the script's defaults


@pytest.mark.parametrize('relevel', ['off', 'on'])
def test_relevel_works_on_top_of_bievr(relevel):
    x = load_bievr({'SKID_R2_RELEVEL': relevel, 'SKID_R2_RELEVEL_TAU_S': '20'})
    assert BIEVR_TYPES <= x.types()
    tau = x.param('fastlio/lio_odom_adapter/relevel_tau_s')
    log = x.param('fastlio/lio_odom_adapter/relevel_status_log')
    if relevel == 'on':
        assert tau == 20.0 and log == '/tmp/lio_launch_test/robot2_relevel_status.jsonl'
    else:
        assert tau is None and log is None


@pytest.mark.parametrize('backend', ['gt', 'fastlio', 'kissicp', 'kissimu'])
def test_other_backends_get_nothing_of_bievr(backend):
    x = base.load('robot2', {'SKID_R2_LIO_BACKEND': backend})
    assert not x.types() & BIEVR_TYPES
    assert not [k for k in x.params if 'bievr' in k]
    assert not [n for n in x.nodes.values() if 'bievr' in n.name or 'bievr' in (n.args or '')]
    base.check_backend(x, backend)


def test_the_other_robots_keep_their_backend_beside_bievr():
    env = {'SKID_R1_LIO_BACKEND': 'fastlio', 'SKID_R2_LIO_BACKEND': 'bievr', 'SKID_R3_LIO_BACKEND': 'kissimu'}
    base.check_backend(base.load('robot1', env), 'fastlio')
    base.check_backend(base.load('robot3', env), 'kissimu')
    assert not base.load('robot1', env).types() & BIEVR_TYPES
    assert not base.load('robot3', env).types() & BIEVR_TYPES


def test_scene_profile_accepts_bievr_for_robot2_only():
    path = os.path.join(base.SKID, 'scripts', 'load_scene_profile.py')
    spec = importlib.util.spec_from_file_location('load_scene_profile', path)
    profile = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(profile)
    # the planners of the campus run: without them the profile is refused for another reason (no TARE in this tree)
    run = {'SKID_PLANNER': 'gbplanner', 'SKID_R3_PLANNER': 'gbplanner', 'SKID_DRONE_MODE': 'aerial'}
    assert profile.load_profile('campus', dict(run, SKID_R2_LIO_BACKEND='bievr')) is not None
    for env in ({'SKID_R1_LIO_BACKEND': 'bievr'}, {'SKID_R3_LIO_BACKEND': 'bievr'}, {'SKID_LIO_BACKEND': 'bievr'}):
        with pytest.raises(ValueError, match='LIO_BACKEND'):
            profile.load_profile('campus', dict(run, **env))
    with pytest.raises(ValueError, match='or bievr'):
        profile.load_profile('campus', dict(run, SKID_R2_LIO_BACKEND='bievrx'))
