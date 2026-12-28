"""robot.launch + include/lio_backend.launch: the nodes and parameters each odometry backend gets (SKID_LIO_BACKEND,
per robot SKID_R<n>_LIO_BACKEND), loaded with roslaunch's own XML loader (nothing is started; the robot description
xacro runs). Needs the built workspace on ROS_PACKAGE_PATH (source devel/setup.bash).

    python3 -m pytest -p no:cacheprovider exploration/envs/common/ros1/skid_exploration/test/test_robot_launch_lio_backend.py
"""
import os
import subprocess
import sys

import pytest

sys.dont_write_bytecode = True
roslaunch = pytest.importorskip('roslaunch')
import roslaunch.config  # noqa: E402
import roslaunch.xmlloader  # noqa: E402


def _package(name):
    try:
        return subprocess.check_output(['rospack', 'find', name], stderr=subprocess.DEVNULL, text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


SKID = _package('skid_exploration')
pytestmark = pytest.mark.skipif(SKID is None, reason='skid_exploration is not on ROS_PACKAGE_PATH (source the workspace)')
ROBOTS = {   # robot -> (platform, lidar_type) of the run 12 fleet (configs/skidpp.env)
    'robot1': ('scout', 'os1'),
    'robot2': ('anymal_c', 'avia'),
    'robot3': ('drone', 'mid360'),
}
ENV_KEYS = ('SKID_LIO_BACKEND', 'SKID_R1_LIO_BACKEND', 'SKID_R2_LIO_BACKEND', 'SKID_R3_LIO_BACKEND',
            'SKID_DRONE_MODE', 'KISS_IMU_ROOT', 'SKID_R1_PLANNER', 'SKID_R2_PLANNER', 'SKID_R3_PLANNER', 'SKID_R2_NAV',
            'SKID_ANYMAL_CONTROLLER', 'SKID_R2_RELEVEL', 'SKID_R2_RELEVEL_TAU_S',
            # set by the exploration image (/opt/kiss_pydeps38); the launch defaults are what is tested here
            'SKID_KISSIMU_PYTHONPATH', 'SKIDPP_KISS_IMU')


class Loaded:
    def __init__(self, cfg, robot):
        self.robot = robot
        self.nodes = {(n.namespace.rstrip('/'), n.name): n for n in cfg.nodes}
        self.params = {k: v.value for k, v in cfg.params.items()}

    def node(self, ns, name):
        return self.nodes.get(('/%s%s' % (self.robot, ns), name))

    def types(self):
        return {n.type for n in self.nodes.values()}

    def param(self, key):
        return self.params.get('/%s/%s' % (self.robot, key))


def load(robot, env):
    platform, lidar = ROBOTS[robot]
    saved = dict(os.environ)
    try:
        for key in ENV_KEYS:
            os.environ.pop(key, None)
        os.environ['SKID_DRONE_MODE'] = 'aerial'
        os.environ.update(env)
        cfg = roslaunch.config.ROSLaunchConfig()
        roslaunch.xmlloader.XmlLoader(resolve_anon=False).load(
            os.path.join(SKID, 'launch', 'include', 'robot.launch'), cfg, verbose=False,
            argv=['robot:=' + robot, 'scenario:=campus', 'log_dir:=/tmp/lio_launch_test', 'gazebo_seed:=103',
                  'platform:=' + platform, 'lidar_type:=' + lidar])
        return Loaded(cfg, robot)
    finally:
        os.environ.clear()
        os.environ.update(saved)


BACKEND_TYPES = {'fastlio': 'fastlio_mapping', 'kissicp': 'kiss_odom.py', 'kissimu': 'kiss_imu_node.py'}
GT_TYPES = {'gt_odom_bridge.py', 'aerial_gt_odom_bridge'}


def check_backend(x, backend):
    types = x.types()
    is_gt = backend == 'gt'
    assert x.param('fastlio_gravity_adapter/input_odometry_is_gt') is is_gt
    assert x.param('fastlio_gravity_adapter/input_gravity_is_gt') is is_gt
    assert 'fastlio_cloud_filter' in types and 'fastlio_gravity_adapter' in types
    if is_gt:
        assert types & GT_TYPES
        assert not types & set(BACKEND_TYPES.values()) and 'lio_odom_adapter.py' not in types
        return
    assert not types & GT_TYPES, 'a GT odometry bridge runs beside the %s backend' % backend
    assert {t for t in types if t in BACKEND_TYPES.values()} == {BACKEND_TYPES[backend]}
    adapter = x.node('/fastlio', 'lio_odom_adapter')
    assert adapter is not None and adapter.required
    assert x.param('fastlio/lio_odom_adapter/input_odometry_topic') == '/%s/lio_core/odometry' % x.robot
    assert x.param('fastlio/lio_odom_adapter/odometry_topic') == '/%s/fastlio/odometry' % x.robot
    assert x.param('fastlio/lio_odom_adapter/gravity_topic') == '/%s/fastlio/gravity' % x.robot
    assert x.param('fastlio/lio_odom_adapter/imu_topic') == '/%s/fastlio/imu' % x.robot


@pytest.mark.parametrize('robot', sorted(ROBOTS))
def test_default_is_gt(robot):
    check_backend(load(robot, {}), 'gt')


@pytest.mark.parametrize('robot', sorted(ROBOTS))
@pytest.mark.parametrize('backend', ['gt', 'fastlio', 'kissicp', 'kissimu'])
def test_each_backend_on_each_robot(robot, backend):
    check_backend(load(robot, {'SKID_LIO_BACKEND': backend}), backend)


# Holistic Fusion was removed 2026-12-22: the old value stops the load with a message that says so.
@pytest.mark.parametrize('env', [{'SKID_R2_LIO_BACKEND': 'fastlio_hf'}, {'SKID_LIO_BACKEND': 'fastlio_hf'}])
def test_fastlio_hf_is_refused_as_removed(env):
    with pytest.raises(Exception) as error:
        load('robot2', env)
    assert 'removed 2026-12-22 (Holistic Fusion); use fastlio' in str(error.value)


@pytest.mark.parametrize('robot', sorted(ROBOTS))
def test_no_removed_node_or_topic_in_any_backend(robot):
    for backend in ('gt', 'fastlio', 'kissicp', 'kissimu'):
        x = load(robot, {'SKID_LIO_BACKEND': backend})
        assert not [n for n in x.nodes if '/lio_core/hf' in n[0]]
        assert not [k for k in x.params if '/lio_core/hf/' in k]


@pytest.mark.parametrize('robot,sensor,fov,blind', [('robot1', 'os1', 360, 1.0), ('robot2', 'avia', 80, 0.5),
                                                    ('robot3', 'mid360', 360, 0.8)])
def test_fastlio_gets_its_sensor_config_and_the_gated_streams(robot, sensor, fov, blind):
    x = load(robot, {'SKID_LIO_BACKEND': 'fastlio'})
    node = x.node('/lio_core', 'fastlio_mapping')
    assert node is not None and node.package == 'fast_lio' and node.required
    assert x.param('lio_core/common/lid_topic') == '/%s/fastlio/points' % robot
    assert x.param('lio_core/common/imu_topic') == '/%s/fastlio/imu' % robot
    assert x.param('lio_core/preprocess/lidar_type') == 4
    assert x.param('lio_core/mapping/fov_degree') == fov
    assert x.param('lio_core/preprocess/blind') == blind
    # level LiDAR/IMU reference frame: identity extrinsic, not estimated (see config/lio/*.yaml)
    assert x.param('lio_core/mapping/extrinsic_T') == [0.0, 0.0, 0.0]
    assert x.param('lio_core/mapping/extrinsic_R') == [1, 0, 0, 0, 1, 0, 0, 0, 1]
    assert x.param('lio_core/mapping/extrinsic_est_en') is False
    remaps = dict(node.remap_args)
    assert remaps['/Odometry'] == '/%s/lio_core/odometry' % robot
    assert remaps['/tf'] == '/%s/internal_tf/fastlio' % robot     # FAST-LIO's camera_init/body TF stays private


def test_kissimu_on_the_drone_reads_the_mid360_config_from_kiss_imu_root():
    x = load('robot3', {'SKID_LIO_BACKEND': 'kissimu', 'KISS_IMU_ROOT': '/opt/kiss_test'})
    node = x.node('/lio_core', 'kiss_imu')
    assert node is not None and node.package == 'kiss_imu_ros1' and node.required
    assert x.param('lio_core/kiss_imu/config') == '/opt/kiss_test/configs/sim/mid360.yaml'
    assert x.param('lio_core/kiss_imu/points_topic') == '/robot3/fastlio/points'
    assert x.param('lio_core/kiss_imu/imu_topic') == '/robot3/fastlio/imu'
    assert x.param('lio_core/kiss_imu/odom_topic') == '/robot3/lio_core/odometry'
    assert x.param('lio_core/kiss_imu/publish_tf') is False
    assert x.param('lio_core/kiss_imu/warmstart_mode') == 'off'
    env = dict(node.env_args)
    assert env['KISS_IMU_ROOT'] == '/opt/kiss_test'
    assert env['PYTHONPATH'].startswith('/kiss/.pydeps38:')


def test_kissimu_default_root_is_kiss():
    x = load('robot3', {'SKID_LIO_BACKEND': 'kissimu'})
    assert x.param('lio_core/kiss_imu/config') == '/kiss/configs/sim/mid360.yaml'


@pytest.mark.parametrize('backend,p3d,gt_twist', [('gt', True, True), ('fastlio', False, False),
                                                  ('kissimu', False, False)])
def test_drone_p3d_and_gt_twist_only_with_gt(backend, p3d, gt_twist):
    x = load('robot3', {'SKID_LIO_BACKEND': backend})
    assert ('libgazebo_ros_p3d.so' in x.param('robot_description')) is p3d
    assert x.param('aerial_navigation/use_gt_odometry_twist') is gt_twist
    assert (x.node('/fastlio', 'aerial_gt_odom_bridge') is not None) is (backend == 'gt')


# Run 12 mix: robot1 FAST-LIO, robot2 FAST-LIO, robot3 KISS-IMU; and the per-robot override in both directions.
@pytest.mark.parametrize('env,expected', [
    ({'SKID_LIO_BACKEND': 'fastlio', 'SKID_R3_LIO_BACKEND': 'kissimu'},
     {'robot1': 'fastlio', 'robot2': 'fastlio', 'robot3': 'kissimu'}),
    ({'SKID_R1_LIO_BACKEND': 'fastlio', 'SKID_R2_LIO_BACKEND': 'fastlio', 'SKID_R3_LIO_BACKEND': 'kissimu'},
     {'robot1': 'fastlio', 'robot2': 'fastlio', 'robot3': 'kissimu'}),
    ({'SKID_R1_LIO_BACKEND': 'fastlio'}, {'robot1': 'fastlio', 'robot2': 'gt', 'robot3': 'gt'}),
    ({'SKID_LIO_BACKEND': 'fastlio', 'SKID_R2_LIO_BACKEND': 'gt'}, {'robot1': 'fastlio', 'robot2': 'gt', 'robot3': 'fastlio'}),
])
def test_per_robot_mix(env, expected):
    for robot, backend in expected.items():
        check_backend(load(robot, env), backend)


# The same with the run 11/12 planners (configs/skidpp.env): robot1 CUTE, robot2 GBPlanner 3 + ART + tbai, the drone on
# GBPlanner 3 in its aerial mode.
SKIDPP_PLANNERS = {'SKID_R1_PLANNER': 'cute', 'SKID_R2_PLANNER': 'gbplanner', 'SKID_R2_NAV': 'art',
                 'SKID_R3_PLANNER': 'gbplanner', 'SKID_ANYMAL_CONTROLLER': 'tbai'}


@pytest.mark.parametrize('robot,backend', [('robot1', 'fastlio'), ('robot2', 'fastlio'), ('robot3', 'kissimu')])
def test_run12_mix_with_the_skidpp_planners(robot, backend):
    env = dict(SKIDPP_PLANNERS, SKID_LIO_BACKEND='fastlio', SKID_R3_LIO_BACKEND='kissimu')
    x = load(robot, env)
    check_backend(x, backend)
    if robot == 'robot3':
        assert x.param('aerial_navigation/use_gt_odometry_twist') is False
        assert 'libgazebo_ros_p3d.so' not in x.param('robot_description')


# SKID_R2_RELEVEL=on|off (default off): robot2's lio_odom_adapter gets the re-level's two parameters, nobody else
# gets anything; off (or unset) adds no parameter at all, so the launch is the one before the switch existed.
RELEVEL_KEYS = ('fastlio/lio_odom_adapter/relevel_tau_s', 'fastlio/lio_odom_adapter/relevel_status_log')
RUN13_LIO = {'SKID_R1_LIO_BACKEND': 'fastlio', 'SKID_R2_LIO_BACKEND': 'fastlio', 'SKID_R3_LIO_BACKEND': 'kissimu'}


def relevel_params(x):
    return {k: v for k, v in x.params.items() if 'relevel' in k}


@pytest.mark.parametrize('robot', sorted(ROBOTS))
@pytest.mark.parametrize('env', [{}, {'SKID_R2_RELEVEL': 'off'}, {'SKID_R2_RELEVEL': 'off', 'SKID_R2_RELEVEL_TAU_S': '7'},
                                 {'SKID_R2_RELEVEL_TAU_S': '7'}])
def test_relevel_off_adds_no_parameter_and_changes_nothing(robot, env):
    x = load(robot, dict(RUN13_LIO, **env))
    assert relevel_params(x) == {}
    base = load(robot, RUN13_LIO)
    assert x.params == base.params
    assert sorted(x.nodes) == sorted(base.nodes)


def test_relevel_on_reaches_robot2_only():
    env = dict(RUN13_LIO, SKID_R2_RELEVEL='on')
    x = load('robot2', env)
    assert relevel_params(x) == {'/robot2/fastlio/lio_odom_adapter/relevel_tau_s': 20.0,
                                 '/robot2/fastlio/lio_odom_adapter/relevel_status_log':
                                     '/tmp/lio_launch_test/robot2_relevel_status.jsonl'}
    assert isinstance(x.param(RELEVEL_KEYS[0]), float)
    check_backend(x, 'fastlio')
    # every other parameter and every node is the same as with the switch off
    off = load('robot2', RUN13_LIO)
    assert {k: v for k, v in x.params.items() if 'relevel' not in k} == off.params
    assert sorted(x.nodes) == sorted(off.nodes)
    for robot in ('robot1', 'robot3'):
        assert relevel_params(load(robot, env)) == {}
        assert load(robot, env).params == load(robot, RUN13_LIO).params


def test_relevel_time_constant_comes_from_the_environment():
    x = load('robot2', dict(RUN13_LIO, SKID_R2_RELEVEL='on', SKID_R2_RELEVEL_TAU_S='7.5'))
    assert x.param(RELEVEL_KEYS[0]) == 7.5


@pytest.mark.parametrize('backend', ['kissicp', 'kissimu'])
def test_relevel_on_works_with_the_other_estimated_backends(backend):
    x = load('robot2', {'SKID_R2_LIO_BACKEND': backend, 'SKID_R2_RELEVEL': 'on'})
    assert x.param(RELEVEL_KEYS[0]) == 20.0
    check_backend(x, backend)


def test_relevel_on_with_gt_odometry_has_no_adapter_and_no_parameter():
    x = load('robot2', {'SKID_R2_LIO_BACKEND': 'gt', 'SKID_R2_RELEVEL': 'on'})
    assert relevel_params(x) == {}
    check_backend(x, 'gt')


def test_relevel_bad_value_stops_the_load():
    with pytest.raises(Exception) as error:
        load('robot2', dict(RUN13_LIO, SKID_R2_RELEVEL='yes'))
    assert 'relevel must be on or off' in str(error.value)
