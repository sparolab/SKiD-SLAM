"""robot.launch + include/lio_backend.launch with SKID_R2_LIO_BACKEND=fastlio_hf (FAST-LIO + Holistic Fusion, ANYmal):
nodes, topics, frames and HF parameters, loaded with roslaunch's XML loader (nothing is started). Needs the built
workspace on ROS_PACKAGE_PATH and the HF source configs at SKID_HF_SRC (default /hf_src) and the KISS-IMU repository at
KISS_IMU_ROOT (default /kiss), as in the sim container.

    python3 -m pytest -p no:cacheprovider exploration/envs/common/ros1/skid_exploration/test/test_robot_launch_fastlio_hf.py
"""
import importlib.util
import os
import sys

import pytest
import yaml

sys.dont_write_bytecode = True
_PATH = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'test_robot_launch_lio_backend.py')
_spec = importlib.util.spec_from_file_location('test_robot_launch_lio_backend', _PATH)
base = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(base)

HF_SRC = os.environ.get('SKID_HF_SRC', '/hf_src')
KISS = os.environ.get('KISS_IMU_ROOT', '/kiss')
OVERRIDES = os.path.join(KISS, 'tools', 'legged', 'hf', 'anymal_sim_overrides.yaml')
pytestmark = [base.pytestmark,
              pytest.mark.skipif(not os.path.isdir(os.path.join(HF_SRC, 'ros', 'examples', 'anymal_estimator_graph')),
                                 reason='no Holistic Fusion source at SKID_HF_SRC=%s' % HF_SRC),
              pytest.mark.skipif(not os.path.isfile(OVERRIDES), reason='no HF sim overrides at %s' % OVERRIDES)]
base.ENV_KEYS = base.ENV_KEYS + ('SKID_HF_SRC', 'SKID_HF_IMU_TOPIC', 'SKID_HF_LOG_DIR', 'SKID_HF_OUTPUT')
def remaps(node):
    return {tuple(r) for r in node.remap_args}


HF_TYPES = {'fastlio_mapping', 'hf_node.sh', 'hf_odom_fuser.py', 'static_transform_publisher'}


def load_hf(env=None):
    e = {'SKID_R2_LIO_BACKEND': 'fastlio_hf', 'SKID_HF_SRC': HF_SRC, 'KISS_IMU_ROOT': KISS}
    e.update(env or {})
    return base.load('robot2', e)


def test_fastlio_hf_replaces_the_gt_bridge_and_feeds_the_same_adapter():
    x = load_hf()
    types = x.types()
    assert not types & base.GT_TYPES
    assert HF_TYPES <= types
    assert not types & {'kiss_odom.py', 'kiss_imu_node.py'}
    assert x.param('fastlio_gravity_adapter/input_odometry_is_gt') is False
    assert x.param('fastlio_gravity_adapter/input_gravity_is_gt') is False
    adapter = x.node('/fastlio', 'lio_odom_adapter')
    assert adapter is not None and adapter.required
    assert x.param('fastlio/lio_odom_adapter/input_odometry_topic') == '/robot2/lio_core/odometry'
    assert x.param('fastlio/lio_odom_adapter/odometry_topic') == '/robot2/fastlio/odometry'
    assert x.param('fastlio/lio_odom_adapter/gravity_topic') == '/robot2/fastlio/gravity'


def test_fastlio_writes_hf_input_not_the_backend_output():
    x = load_hf()
    fl = x.node('/lio_core', 'fastlio_mapping')
    assert fl is not None and fl.required
    assert ('/Odometry', '/robot2/lio_core/odometry_fl') in remaps(fl)
    assert ('/tf', '/robot2/internal_tf/fastlio') in remaps(fl)
    assert x.param('lio_core/common/lid_topic') == '/robot2/fastlio/points'
    assert x.param('lio_core/common/imu_topic') == '/robot2/fastlio/imu'
    assert x.param('lio_core/mapping/fov_degree') == 80      # the Avia config
    # plain fastlio is unchanged: FAST-LIO is the backend output
    y = base.load('robot2', {'SKID_R2_LIO_BACKEND': 'fastlio'})
    assert ('/Odometry', '/robot2/lio_core/odometry') in remaps(y.node('/lio_core', 'fastlio_mapping'))
    assert 'hf_node.sh' not in y.types() and 'hf_odom_fuser.py' not in y.types()


def test_hf_node_gate_j_method_inputs_and_private_tf():
    x = load_hf()
    n = x.node('/lio_core/hf', 'anymal_estimator_node')
    assert n is not None and n.required and n.package == 'skid_exploration' and n.type == 'hf_node.sh'
    remaps = dict(n.remap_args)
    assert remaps['/imu_topic'] == '/robot2/fastlio/imu'
    assert remaps['/lidar_odometry_topic'] == '/robot2/lio_core/odometry_fl'
    assert remaps['/holistic_fusion/opt_odometry_world_imu'] == '/robot2/lio_core/hf/opt_odometry_world_imu'
    assert remaps['/holistic_fusion/est_odometry_world_imu'] == '/robot2/lio_core/hf/est_odometry_world_imu'
    assert remaps['/tf'] == '/robot2/internal_tf/hf' and remaps['/tf_static'] == '/robot2/internal_tf/hf_static'
    p = 'lio_core/hf/anymal_estimator_node/'
    assert x.param(p + 'launch/usingGnssUnary') is False
    assert x.param(p + 'launch/usingLioUnary') is True
    assert x.param(p + 'launch/usingLioBetween') is False
    assert x.param(p + 'launch/usingLeggedBetween') is False
    assert x.param(p + 'launch/usingLeggedVelocityUnary') is False      # no leg term
    assert x.param(p + 'launch/usingLeggedKinematics') is False


def test_hf_overrides_are_loaded_last_and_win():
    x = load_hf()
    p = 'lio_core/hf/anymal_estimator_node/'
    with open(OVERRIDES) as f:
        ov = yaml.safe_load(f)
    for group, values in ov.items():
        for key, value in values.items():
            assert x.param(p + group + '/' + key) == value, (group, key)
    assert x.param(p + 'sensor_params/imuRate') == 200
    assert x.param(p + 'extrinsics/imuFrame') == 'hf_imu'
    assert x.param(p + 'extrinsics/lioOdometryFrame') == 'hf_lidar'
    assert x.param(p + 'noise_params/earthRotationCompensation') is False


def test_hf_static_frames_match_the_anymal_velodyne_and_fastlio_body():
    x = load_hf()
    bi = x.node('/lio_core/hf', 'tf_base_imu')
    il = x.node('/lio_core/hf', 'tf_imu_lidar')
    assert bi.args.split() == ['0.25', '0', '0.45', '0', '0', '0', 'hf_base', 'hf_imu']
    assert il.args.split() == ['0', '0', '0', '0', '0', '0', 'hf_imu', 'hf_lidar']
    for n in (bi, il):
        assert ('/tf_static', '/robot2/internal_tf/hf_static') in remaps(n)


def test_fuser_wiring():
    x = load_hf()
    n = x.node('/lio_core/hf', 'hf_odom_fuser')
    assert n is not None and n.required
    p = 'lio_core/hf/hf_odom_fuser/'
    assert x.param(p + 'fastlio_topic') == '/robot2/lio_core/odometry_fl'
    assert x.param(p + 'hf_topic') == '/robot2/lio_core/hf/opt_odometry_world_imu'
    assert x.param(p + 'output_topic') == '/robot2/lio_core/odometry'


def test_hf_output_option():
    assert load_hf().param('lio_core/hf/hf_odom_fuser/hf_topic') == '/robot2/lio_core/hf/opt_odometry_world_imu'
    x = load_hf({'SKID_HF_OUTPUT': 'est'})
    assert x.param('lio_core/hf/hf_odom_fuser/hf_topic') == '/robot2/lio_core/hf/est_odometry_world_imu'


def test_raw_imu_option():
    x = load_hf({'SKID_HF_IMU_TOPIC': '/robot2/imu/data'})
    assert dict(x.node('/lio_core/hf', 'anymal_estimator_node').remap_args)['/imu_topic'] == '/robot2/imu/data'


def test_hf_respawn_option():
    """SKID_HF_RESPAWN=on: the HF node is respawned instead of required, and the fuser detects its restart."""
    x = load_hf()
    n = x.node('/lio_core/hf', 'anymal_estimator_node')
    assert n.required and not n.respawn
    assert float(x.param('lio_core/hf/hf_odom_fuser/restart_gap_s')) == 0.0
    x = load_hf({'SKID_HF_RESPAWN': 'on'})
    n = x.node('/lio_core/hf', 'anymal_estimator_node')
    assert not n.required and n.respawn and float(n.respawn_delay) == 2.0
    assert float(x.param('lio_core/hf/hf_odom_fuser/restart_gap_s')) == 3.0
    assert x.node('/lio_core/hf', 'hf_odom_fuser').required

@pytest.mark.parametrize('robot,backend', [('robot1', 'fastlio'), ('robot2', 'fastlio_hf'), ('robot3', 'kissimu')])
def test_run12_mix_with_hf(robot, backend):
    env = {'SKID_LIO_BACKEND': 'fastlio', 'SKID_R2_LIO_BACKEND': 'fastlio_hf', 'SKID_R3_LIO_BACKEND': 'kissimu',
           'SKID_HF_SRC': HF_SRC, 'KISS_IMU_ROOT': KISS}
    x = base.load(robot, env)
    types = x.types()
    assert not types & base.GT_TYPES
    has_hf = {'hf_node.sh', 'hf_odom_fuser.py'} <= types
    assert has_hf is (backend == 'fastlio_hf')
    if backend == 'kissimu':
        assert 'kiss_imu_node.py' in types and 'fastlio_mapping' not in types
    else:
        assert 'fastlio_mapping' in types
    assert x.param('fastlio/lio_odom_adapter/input_odometry_topic') == '/%s/lio_core/odometry' % robot
