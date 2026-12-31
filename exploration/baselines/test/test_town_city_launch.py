"""The four baselines in the town and the city of HERCULES: the settings of a run and the whole launch file, expanded. Nothing is started.
Needs roslaunch and the built packages of the baselines (image skid-slam:baselines).

    python3 -m pytest -p no:cacheprovider exploration/baselines/test/test_town_city_launch.py"""
import os
import subprocess

import pytest

roslaunch = pytest.importorskip('roslaunch')
import roslaunch.config  # noqa: E402
import roslaunch.xmlloader  # noqa: E402

ROOT = os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
HERC = os.path.join(ROOT, 'envs', 'hercules', 'ros1')
HEIGHT = {'robot1': (0.45, 0.574), 'robot2': (0.15, 0.467)}      # the LiDAR above the body origin, above the ground
TARE = '/%s/sensor_coverage_planner/tare_planner_node'


def expanded(scene, method):
    """(parameters, nodes) of the run"""
    script = ('source %s/settings.sh; hercules_settings >&2 || exit 1; set -a; source <(python3 %s/checks/map_facts.py %s/maps/%s.json %s/config/rf_%s.yaml); env -0'
              % (HERC, HERC, HERC, scene, HERC, scene))
    env = dict({k: v for k, v in os.environ.items() if not k.startswith(('SKID_', 'HERCULES_')) or k in ('SKID_WS',)}, ROOT=ROOT, HERCULES_MAP=scene, HERCULES_METHOD=method)
    out = subprocess.run(['bash', '-uc', script], stdout=subprocess.PIPE, env=env, check=True).stdout.decode()
    keep = dict(os.environ)
    for k in [k for k in os.environ if k.startswith('SKID_') and k != 'SKID_WS']:
        del os.environ[k]
    os.environ.update(x.split('=', 1) for x in out.split('\0') if x.startswith('SKID_'))
    try:
        c = roslaunch.config.ROSLaunchConfig()
        roslaunch.xmlloader.XmlLoader(resolve_anon=False).load(
            os.path.join(HERC, 'launch', 'hercules_three.launch'), c, verbose=False,
            argv=['log_dir:=/run', 'scenario:=hercules_' + scene, 'fence:=%s/config/fence_%s.yaml' % (HERC, scene), 'task_time_limit_s:=1', 'task_distance_limit_m:=1'])
    finally:
        os.environ.clear()
        os.environ.update(keep)
    assert not c.config_errors
    return {k: v.value for k, v in c.params.items()}, {n.namespace + n.name for n in c.nodes}


@pytest.fixture(scope='module', params=[(s, m) for s in ('town', 'city') for m in ('mgg', 'heha', 'mtare', 'muitare')], ids=lambda p: '-'.join(p))
def run(request):
    return request.param + expanded(*request.param)


def test_the_ground_robots_have_the_method_and_the_drone_our_planner(run):
    scene, method, P, N = run
    for r in HEIGHT:
        planner = {'mgg': '/%s/mggplanner_node', 'heha': '/%s/heha_robot_bridge', 'mtare': '/%s/mtare/sensor_coverage_planner/tare_planner_node', 'muitare': TARE}[method] % r
        assert planner in N
        assert '/%s/gbplanner_node' % r not in N and '/%s/coop_node' % r not in N
    assert '/robot3/gbplanner_node' in N and '/robot3/coop_node' not in N
    assert ('/heha/planner_node' in N) == (method == 'heha')


def test_the_lidar_heights_are_these_robots(run):
    scene, method, P, N = run
    for r, (origin, ground) in HEIGHT.items():
        if method == 'mgg':
            assert (P['/%s/mgg_frames_bridge/sensor_offset_z' % r], P['/%s/mggplanner_node/PlanningParams/robot_height' % r]) == (origin, ground)
        elif method == 'heha':
            assert P['/%s/heha_robot_bridge/sensor_offset_z' % r] == origin
        elif method == 'mtare':
            assert (P['/%s/mtare/frame/sensor_above_origin' % r], P['/%s/mtare/frame/sensor_above_ground' % r]) == (origin, ground)
            assert P['/%s/mtare/sensor_coverage_planner/tare_planner_node/kViewPointHeightFromTerrain' % r] == ground
        else:
            assert P[TARE % r + '/kViewPointHeightFromTerrain'] == ground
    if method == 'heha':
        assert P['/robot3/heha_robot_bridge/sensor_offset_z'] == 0.15


def test_the_files_are_this_scenes(run):
    scene, method, P, N = run
    if method == 'heha':
        assert {os.path.basename(v) for k, v in P.items() if k.endswith('/params_file')} == {'hercules_%s.yaml' % scene}
    if method in ('mtare', 'muitare'):
        assert {v for k, v in P.items() if k.endswith('/config_environment')} == {'campus'}
    if method == 'mtare':
        assert {P['/%s/mtare/frame/scene' % r] for r in HEIGHT} == {'hercules_' + scene}


def test_no_ground_robot_waits_for_a_fence_that_is_not_there(run):
    scene, method, P, N = run
    assert {n for n in N if n.endswith('/scene_fence')} == ({'/robot3/scene_fence'} if scene == 'city' else set())
    for r in HEIGHT:
        assert '/%s/mgg_graph_relay/fence_parameters' % r not in P and '/%s/mtare/frame/fence_parameters' % r not in P
        assert not P.get('/%s/tare_inputs/fence' % r, False)
        assert not P.get('/%s/mggplanner_node/PlanningParams/geofence_before_first_plan' % r, False)
