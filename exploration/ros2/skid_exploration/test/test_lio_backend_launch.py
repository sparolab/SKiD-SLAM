"""lio_backend.launch.py: the nodes, names, parameters and remaps each backend gets, and the refusals (nothing is started).
The same expectations as the ROS 1 tests test_robot_launch_lio_backend.py and test_robot_launch_bievr.py. The backends'
packages do not have to be built: their lookup is replaced."""
import importlib.util
import os
import sys

import pytest
from launch import LaunchContext
from launch.actions import Shutdown

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
PATH = os.path.join(HERE, '..', 'launch', 'include', 'lio_backend.launch.py')
KEYS = ('SKID_LIO_BACKEND', 'SKID_R1_LIO_BACKEND', 'SKID_R2_LIO_BACKEND', 'SKID_R3_LIO_BACKEND', 'SKID_R1_PLATFORM',
        'SKID_R2_PLATFORM', 'SKID_R3_PLATFORM', 'KISS_IMU_ROOT', 'SKID_KISSIMU_PYTHONPATH', 'SKID_KISSIMU_OVERRIDES',
        'SKID_KISSIMU_WARMSTART', 'SKID_KISSIMU_OUT', 'SKID_BIEVR_SENSOR_CONFIG', 'SKID_BIEVR_PARAMS')
BIEVR = os.path.join(HERE, '..', '..', '..', 'envs', 'common', 'ros1', 'bievr_lio_ros1')


@pytest.fixture
def lio(monkeypatch, tmp_path):
    for k in KEYS:
        monkeypatch.delenv(k, raising=False)
    spec = importlib.util.spec_from_file_location('lio_backend_launch', PATH)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    monkeypatch.setattr(m, 'executable', lambda package, name, why: '/bin/true')
    share = {'skid_exploration': os.path.join(HERE, '..'), 'bievr_lio_ros2': BIEVR}
    monkeypatch.setattr(m, 'get_package_share_directory', lambda p: os.path.realpath(share[p]))
    root = tmp_path / 'kiss'
    (root / 'configs' / 'sim').mkdir(parents=True)
    (root / 'deps').mkdir()
    for s in ('avia', 'mid360', 'os1'):
        (root / 'configs' / 'sim' / (s + '.yaml')).write_text('{}')
    monkeypatch.setenv('KISS_IMU_ROOT', str(root))
    monkeypatch.setenv('SKID_KISSIMU_PYTHONPATH', str(root / 'deps'))
    m.root = str(root)
    return m


class Started:
    """One Node action, evaluated."""

    def __init__(self, node, context):
        node._perform_substitutions(context)
        context.extend_locals({'ros_specific_arguments': {'name': '', 'ns': ''}})   # as Node.execute does
        self.name, self.package, self.executable = node.node_name, node.node_package, node.node_executable
        self.args = [''.join(s.perform(context) for s in a) for a in node.cmd]
        self.remaps = {}
        self.params = {}
        import yaml
        for i, a in enumerate(self.args):
            if a == '-r' and ':=' in self.args[i + 1]:
                k, v = self.args[i + 1].split(':=', 1)
                self.remaps[k] = v
            if a == '--params-file':
                with open(self.args[i + 1]) as f:
                    for section in yaml.load(f, Loader=yaml.UnsafeLoader).values():   # launch_ros writes a list as a tuple
                        self.params.update(flat(section['ros__parameters']))
        self.required = any(isinstance(h, Shutdown) for h in [node._ExecuteLocal__on_exit]) if hasattr(
            node, '_ExecuteLocal__on_exit') else None
        self.env = {''.join(s.perform(context) for s in k): ''.join(s.perform(context) for s in v)
                    for k, v in (node.additional_env or [])}


def flat(d, prefix=''):
    out = {}
    for k, v in d.items():
        out.update(flat(v, prefix + k + '.') if isinstance(v, dict) else {prefix + k: v})
    return out


def load(m, robot, sensor, **args):
    context = LaunchContext()
    context.launch_configurations.update({'robot': robot, 'sensor': sensor, 'backend': '', 'platform': '', 'relevel': 'off',
                                          'relevel_tau_s': '20.0', 'log_dir': '', 'use_sim_time': 'true'})
    context.launch_configurations.update(args)
    return {s.name: s for s in (Started(n, context) for n in m.nodes(context))}


def check_adapter(x, robot):
    a = x['/%s/fastlio/lio_odom_adapter' % robot]
    assert (a.package, a.executable) == ('skid_exploration', 'lio_odom_adapter.py') and a.required is not False
    assert a.params == {'robot': robot, 'input_odometry_topic': '/%s/lio_core/odometry' % robot,
                        'imu_topic': '/%s/fastlio/imu' % robot, 'points_topic': '/%s/fastlio/points' % robot,
                        'odometry_topic': '/%s/fastlio/odometry' % robot, 'gravity_topic': '/%s/fastlio/gravity' % robot}


@pytest.mark.parametrize('robot,sensor,fov,blind', [('robot1', 'os1', 360.0, 1.0), ('robot2', 'avia', 80.0, 0.5),
                                                    ('robot3', 'mid360', 360.0, 0.8)])
def test_fastlio(lio, robot, sensor, fov, blind):
    x = load(lio, robot, sensor, backend='fastlio')
    assert len(x) == 2
    check_adapter(x, robot)
    n = x['/%s/lio_core/fastlio_mapping' % robot]
    assert (n.package, n.executable) == ('fast_lio', 'fastlio_mapping') and n.required is not False
    p = n.params
    assert p['common.lid_topic'] == '/%s/fastlio/points' % robot and p['common.imu_topic'] == '/%s/fastlio/imu' % robot
    assert (p['preprocess.lidar_type'], p['mapping.fov_degree'], p['preprocess.blind']) == (104, fov, blind)
    assert p['use_sim_time'] is True
    assert n.remaps['/Odometry'] == '/%s/lio_core/odometry' % robot
    assert n.remaps['/tf'] == '/%s/internal_tf/fastlio' % robot


def test_bievr(lio):
    x = load(lio, 'robot2', 'avia', backend='bievr')
    assert len(x) == 3
    check_adapter(x, 'robot2')
    n = x['/robot2/lio_core/bievr_lio']
    outputs = ('odom', 'bias/acc', 'bias/gyro', 'points/registered', 'points/fine', 'points/coarse', 'points/effective',
               'points/undistorted')
    expected = {'/bievr_lio_in/points': '/robot2/lio_core/points_timed', '/bievr_lio_in/imu': '/robot2/fastlio/imu',
                '/tf': '/robot2/internal_tf/bievr'}
    expected.update({'/bievr_lio/' + t: '/robot2/lio_core/bievr_lio/' + t for t in outputs})
    assert {k: v for k, v in n.remaps.items() if not k.startswith('__')} == expected
    a = dict(zip(n.args[1:5:2], n.args[2:5:2]))
    assert a == {'--sensor_config_file': os.path.join(os.path.realpath(BIEVR), 'config', 'bievr_avia.yaml'),
                 '--params_file': os.path.join(os.path.realpath(BIEVR), 'config', 'params.yaml')}
    r = x['/robot2/lio_core/bievr_odom_relay']
    assert r.required is not False
    assert r.params == {'robot': 'robot2', 'points_topic': '/robot2/fastlio/points',
                        'timed_points_topic': '/robot2/lio_core/points_timed', 'imu_topic': '/robot2/fastlio/imu',
                        'input_topic': '/robot2/lio_core/bievr_lio/odom', 'output_topic': '/robot2/lio_core/odometry'}


def test_kissimu(lio, monkeypatch):
    x = load(lio, 'robot3', 'mid360', backend='kissimu')
    assert len(x) == 2
    check_adapter(x, 'robot3')
    n = x['/robot3/lio_core/kiss_imu']
    assert (n.package, n.executable) == ('kiss_imu_ros2', 'kiss_imu_node')
    assert n.params == {'config': lio.root + '/configs/sim/mid360.yaml', 'warmstart_mode': 'off', 'out_dir': '',
                        'points_topic': '/robot3/fastlio/points', 'imu_topic': '/robot3/fastlio/imu',
                        'odom_topic': '/robot3/lio_core/odometry', 'publish_tf': False}   # no use_sim_time
    assert n.env['KISS_IMU_ROOT'] == lio.root and n.env['PYTHONPATH'].startswith(lio.root + '/deps:')
    monkeypatch.setenv('SKID_KISSIMU_OVERRIDES', '[run.window=8, io.mode=raw]')
    n = load(lio, 'robot3', 'mid360', backend='kissimu')['/robot3/lio_core/kiss_imu']
    assert list(n.params['overrides']) == ['run.window=8', 'io.mode=raw']


@pytest.mark.parametrize('env,expected', [
    ({'SKID_LIO_BACKEND': 'fastlio', 'SKID_R3_LIO_BACKEND': 'kissimu'}, ('fastlio', 'fastlio', 'kissimu')),
    ({'SKID_R1_LIO_BACKEND': 'fastlio', 'SKID_R2_LIO_BACKEND': 'bievr', 'SKID_R3_LIO_BACKEND': 'kissimu'},
     ('fastlio', 'bievr', 'kissimu'))])
def test_the_backend_comes_from_the_environment(lio, monkeypatch, env, expected):
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    node = {'fastlio': 'fastlio_mapping', 'bievr': 'bievr_lio', 'kissimu': 'kiss_imu'}
    for robot, sensor, b in zip(('robot1', 'robot2', 'robot3'), ('os1', 'avia', 'mid360'), expected):
        assert '/%s/lio_core/%s' % (robot, node[b]) in load(lio, robot, sensor)


@pytest.mark.parametrize('robot,args,env,message', [
    ('robot1', {}, {}, 'gt .the default.: .* not ported'),
    ('robot1', {'backend': 'gt'}, {}, 'not ported'),
    ('robot1', {'backend': 'kissicp'}, {}, 'kissicp: KISS-ICP .* not ported to ROS 2'),
    ('robot2', {'backend': 'fastlio_hf'}, {}, r'removed 2026-12-22 \(Holistic Fusion\); use fastlio'),
    ('robot2', {'backend': 'bievrx'}, {}, 'an ANYmal C also bievr'),
    ('robot1', {'backend': 'orbslam'}, {}, 'must be gt, fastlio, kissicp or kissimu$'),
    ('robot1', {'backend': 'bievr'}, {}, 'ANYmal C only'),
    ('robot3', {}, {'SKID_R3_LIO_BACKEND': 'bievr'}, 'SKID_R3_LIO_BACKEND=bievr: .* ANYmal C only'),
    ('robot2', {'backend': 'bievr'}, {'SKID_R2_PLATFORM': 'scout'}, 'ANYmal C only'),
    ('robot2', {}, {'SKID_LIO_BACKEND': 'bievr'}, 'SKID_LIO_BACKEND=bievr'),
    ('robot2', {'backend': 'bievr', 'sensor': 'os1'}, {}, 'no BIEVR-LIO sensor config for the os1'),
    ('robot2', {'backend': 'bievr'}, {'SKID_BIEVR_PARAMS': '/nonexistent.yaml'}, 'no BIEVR-LIO parameter file'),
    ('robot2', {'backend': 'fastlio', 'sensor': 'vlp16'}, {}, 'no FAST-LIO config for the vlp16'),
    ('robot3', {'backend': 'kissimu'}, {'KISS_IMU_ROOT': '/nonexistent'}, 'no KISS-IMU repository'),
    ('robot3', {'backend': 'kissimu'}, {'SKID_KISSIMU_PYTHONPATH': '/nonexistent'}, 'no KISS-IMU python deps'),
    ('robot2', {'backend': 'fastlio', 'relevel': 'yes'}, {}, 'relevel must be on or off'),
])
def test_refusals(lio, monkeypatch, robot, args, env, message):
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    args = dict({'sensor': 'avia'}, **args)
    with pytest.raises(RuntimeError, match=message):
        load(lio, robot, args.pop('sensor'), **args)


def test_a_backend_that_is_not_built_is_named(monkeypatch):
    spec = importlib.util.spec_from_file_location('lio_backend_launch', PATH)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    with pytest.raises(RuntimeError, match='no such build'):
        m.executable('no_such_package', 'node', 'no such build')


def test_relevel(lio):
    x = load(lio, 'robot2', 'avia', backend='fastlio', relevel='on', relevel_tau_s='20', log_dir='/tmp/l')
    p = x['/robot2/fastlio/lio_odom_adapter'].params
    assert p['relevel_tau_s'] == 20.0 and p['relevel_status_log'] == '/tmp/l/robot2_relevel_status.jsonl'
