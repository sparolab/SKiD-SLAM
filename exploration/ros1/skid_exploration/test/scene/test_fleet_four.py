"""The fleet of four robots (SKID_FLEET=heterogeneous_four) and the unchanged three-robot fleets, without ROS.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/scene/test_fleet_four.py
"""
import importlib.util
import os
import re
import sys

import pytest
import yaml

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
ROS1 = os.path.join(HERE, '..', '..', '..')
EXPLORATION = os.path.realpath(os.path.join(ROS1, '..'))
sys.path.insert(0, os.path.join(HERE, '..'))   # launch_eval.py
sys.path.insert(0, os.path.join(ROS1, 'skid_coop', 'src'))
sys.path.insert(0, os.path.join(ROS1, 'skid_rf_sim', 'python'))
sys.path.insert(0, os.path.join(ROS1, 'skid_rerun', 'python'))
import launch_eval as L  # noqa: E402
from skid_coop import teammate_crop as crop  # noqa: E402
from skid_rerun import colors  # noqa: E402

_spec = importlib.util.spec_from_file_location('load_scene_profile', os.path.join(HERE, '..', '..', 'scripts', 'load_scene_profile.py'))
P = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(P)

CAMPUS = os.path.join(EXPLORATION, 'envs', 'gazebo', 'ros1', 'launch', 'campus_three.launch')
INCLUDE = os.path.join(HERE, '..', '..', 'launch', 'include')
TEAM = ['robot1', 'robot2', 'robot3', 'robot4']
# what configs/skidpp.env gives a run
BASE = {'SKID_R1_PLANNER': 'cute', 'SKID_R2_PLANNER': 'gbplanner', 'SKID_R2_NAV': 'art', 'SKID_R3_PLANNER': 'gbplanner',
        'SKID_DRONE_MODE': 'aerial', 'SKID_R1_LIO_BACKEND': 'fastlio', 'SKID_R2_LIO_BACKEND': 'bievr',
        'SKID_R3_LIO_BACKEND': 'kissimu'}


def profile(fleet=None, **more):
    env = dict(BASE, **more)
    if fleet:
        env['SKID_FLEET'] = fleet
    return P.load_profile('campus', env)


def run_env(fleet=None, **more):
    """the environment run_scene.sh gives the launch"""
    env = dict(BASE, SKID_RERUN='true', **more)
    for k, v in profile(fleet, **more).items():
        env.setdefault(k, ('true' if v else 'false') if isinstance(v, bool) else str(v))
    return env


def campus(env):
    return L.elements(CAMPUS, {'log_dir': '/run', 'task_time_limit_s': 1, 'task_distance_limit_m': 1}, env)


def includes(out, name):
    """the arguments of every include of a launch file, by robot"""
    found, current = {}, None
    for path, a in out:
        if path.endswith('/include'):
            current = {} if a['file'].endswith('/' + name) else None
        elif current is not None and '/include/arg[' in path:
            current[a['name']] = a['value']
            if a['name'] == 'robot':
                found[a['value']] = current
    return found


# ---- the profile
def test_three_robot_fleets_are_as_before():
    for fleet in (None, 'heterogeneous'):
        p = profile(fleet)
        assert p['SKID_ROBOT_COUNT'] == 3 and p['SKID_FLEET'] == 'heterogeneous' and p['SKID_AFFINITY'] == 'inlier'
        assert [p['SKID_R%d_PLATFORM' % n] for n in (1, 2, 3)] == ['scout', 'anymal_c', 'drone']
        assert not [k for k in p if re.match(r'SKID_R[4-9]', k)]
    scouts = P.load_profile('campus', {'SKID_FLEET': 'scouts', 'SKID_PLANNER': 'cute'})
    assert scouts['SKID_ROBOT_COUNT'] == 3 and scouts['SKID_AFFINITY'] == 'solid'
    assert not [k for k in scouts if re.match(r'SKID_R[4-9]', k)]


def test_the_fleet_file_gives_the_team_size_and_types():
    three, four = profile(), profile('heterogeneous_four')
    assert four['SKID_ROBOT_COUNT'] == 4 and four['SKID_AFFINITY'] == 'inlier'
    assert [four['SKID_R%d_PLATFORM' % n] for n in (1, 2, 3, 4)] == ['scout', 'anymal_c', 'drone', 'scout']
    # robots 1-3 have exactly the settings of the three-robot fleet
    assert {k: v for k, v in four.items() if not k.startswith('SKID_R4_')} == dict(
        three, SKID_ROBOT_COUNT=4, SKID_FLEET='heterogeneous_four')
    # robot4 is set up as the first Scout is by the fleet and the run profile
    for suffix in ('PLATFORM', 'LIDAR', 'LASERS', 'VFOV'):
        assert four['SKID_R4_' + suffix] == four['SKID_R1_' + suffix]
    assert four['SKID_R4_PLANNER'] == BASE['SKID_R1_PLANNER'] and four['SKID_R4_LIO_BACKEND'] == BASE['SKID_R1_LIO_BACKEND']


def test_a_wrong_team_size_is_refused():
    for fleet, count in ((None, '4'), ('heterogeneous_four', '3'), ('heterogeneous_four', '5'), (None, '2')):
        with pytest.raises(ValueError, match='robots, asked'):
            profile(fleet, SKID_ROBOT_COUNT=count)
    with pytest.raises(ValueError, match='has 3 robots'):
        profile(None, SKID_R4_PLATFORM='scout')
    with pytest.raises(ValueError):
        P.roster({'SKID_R1_PLATFORM': 'scout', 'SKID_R3_PLATFORM': 'scout'})


@pytest.mark.parametrize('name', ['X', 'Y', 'Z', 'YAW', 'LIDAR', 'LASERS', 'VFOV', 'LIO_BACKEND'])
def test_a_missing_setting_of_robot4_stops_the_run(name):
    with pytest.raises((ValueError, KeyError), match='SKID_R4_' + name):
        profile('heterogeneous_four', **{'SKID_R4_' + name: ''})


def test_a_platform_without_configuration_is_refused():
    with pytest.raises(ValueError, match='go1'):   # known to the launch files, but no planner / coop configuration
        profile('heterogeneous_four', SKID_R4_PLATFORM='go1')
    with pytest.raises(ValueError, match='robot4'):
        profile('heterogeneous_four', SKID_R4_PLANNER='tare')


def test_bievr_is_for_the_anymal_by_type():
    assert profile('heterogeneous_four', SKID_R2_LIO_BACKEND='bievr')
    with pytest.raises(ValueError, match='SKID_R4_LIO_BACKEND=bievr'):
        profile('heterogeneous_four', SKID_R4_LIO_BACKEND='bievr')


# ---- the launch files
def test_three_robots_launch_nothing_of_robot4():
    out = campus(run_env())
    assert 'robot4' not in repr(out) and 'SKID_R4_' not in repr(out)
    assert sorted(includes(out, 'robot.launch')) == TEAM[:3]
    assert {r: a['mates'] for r, a in includes(out, 'skid_robot.launch').items()} == {
        'robot1': 'robot2,robot3', 'robot2': 'robot1,robot3', 'robot3': 'robot1,robot2'}


def test_four_robots_are_launched_as_a_team():
    env = run_env('heterogeneous_four')
    out = campus(env)
    robots = includes(out, 'robot.launch')
    assert sorted(robots) == TEAM == sorted(includes(out, 'rssi_gradient_exploration.launch'))
    # robot4's stack = robot1's but for the name (and SKID_R1_MAX_SPEED / SKID_R4_MAX_SPEED, unset here)
    assert dict(robots['robot4'], robot='') == dict(robots['robot1'], robot='')
    rssi = includes(out, 'rssi_gradient_exploration.launch')
    assert dict(rssi['robot4'], robot='') == dict(rssi['robot1'], robot='')
    merge = includes(out, 'skid_robot.launch')
    assert merge['robot4']['index'] == '4'
    for r in TEAM:
        assert merge[r]['mates'].split(',') == [m for m in TEAM if m != r]
    relay = [a['value'] for p, a in out if p.endswith('/arg[robots]')]
    assert relay == ['[robot1, robot2, robot3, robot4]']


def test_the_start_pose_reaches_the_simulator_side_only():
    """the spawner and, with SKID_SCENE_FENCE=on, the simulator's geofence node, whose areas go to the planner only
    (test_scene_fence.py)"""
    marks = dict(SKID_R4_X='48.123', SKID_R4_Y='1.0456', SKID_R4_Z='1.5377', SKID_R4_YAW='1.5788')
    for fence in ('off', 'on'):
        seen = set()
        for path, a in campus(dict(run_env('heterogeneous_four'), SKID_SCENE_FENCE=fence, **marks)):
            if any(v in repr(a) for v in marks.values()):
                seen.add(re.search(r'node\[(\w+)\]', path).group(1))
        assert seen == ({'sequential_scout_spawner', 'scene_fence'} if fence == 'on' else {'sequential_scout_spawner'})
    users = []   # and no other launch file or node reads the variable
    for folder, _, files in (x for top in ('envs', 'ros1', 'common') for x in os.walk(os.path.join(EXPLORATION, top))):
        for f in files:
            if f.endswith(('.launch', '.py', '.cpp', '.hpp')) and '/test' not in folder:
                text = open(os.path.join(folder, f), errors='replace').read()
                if re.search(r'SKID_R4_(X|Y|Z|YAW)\b', text):
                    users.append(f)
    assert users == ['campus_three.launch']


def test_robot4_without_its_environment_stops_the_launch():
    for name in ('PLATFORM', 'LIDAR', 'X', 'Y', 'Z', 'YAW'):
        env = run_env('heterogeneous_four')
        del env['SKID_R4_' + name]
        with pytest.raises(L.Missing, match='SKID_R4_' + name):
            campus(env)


@pytest.mark.parametrize('name', ['gbplanner.launch', 'gbplanner_rssi.launch'])
def test_the_whole_team_rule_counts_every_robot(name):
    args = {'robot': 'robot2', 'log_dir': '/run', 'platform': 'scout', 'planner': 'cute', 'scenario': 'campus',
            'rssi_guidance': 'true', 'aerial_mode': 'false'}
    for count, env in ((3, {'SKID_ROBOT_COUNT': '3'}), (4, {'SKID_ROBOT_COUNT': '4'}), (3, {})):
        out = L.elements(os.path.join(INCLUDE, name), args, dict(env, SKID_RSSI_GBPLANNER='true'))
        inlet = [(p, a) for p, a in out if 'node[rssi_planner_inlet]' in p]
        assert [a['value'] for p, a in inlet if p.endswith('param[team]')] == [','.join(TEAM[:count])]
        joined = {a['from']: a['to'] for p, a in inlet if a.get('from', '').endswith('/coop/joined')}
        assert joined == {'/%s/coop/joined' % m: '/robot2/skid/mates/%s/joined' % m for m in TEAM[:count] if m != 'robot2'}


def test_the_gradient_node_waits_for_every_robot():
    for count in (3, 4):
        out = L.elements(os.path.join(INCLUDE, 'rssi_gradient_exploration.launch'), {
            'robot': 'robot1', 'log_dir': '/run', 'task_time_limit_s': 1, 'task_distance_limit_m': 1},
            {'SKID_ROBOT_COUNT': str(count)})
        assert [a['value'] for p, a in out if p.endswith('param[team]')] == [','.join(TEAM[:count])]


# ---- radio, crop, viewer
def test_robot4_has_the_radio_of_the_others():
    text = open(os.path.join(ROS1, 'skid_rf_sim', 'config', 'campus_fixed_anchor_three.yaml')).read()
    config = yaml.safe_load(text)
    extra = yaml.safe_load(open(os.path.join(ROS1, 'skid_rf_sim', 'config', 'radio_robot4.yaml')))
    assert list(extra) == ['radios'] and list(extra['radios']) == ['robot4']
    assert extra['radios']['robot4'] == dict(config['radios']['robot1'], model_name='robot4')
    from skid_rf_sim.ipc_contract import ContractError, configured_radios
    assert configured_radios(config)[2] == ('robot1', 'robot2', 'robot3')
    with pytest.raises(ContractError, match='configured'):   # four robots need the fourth radio
        configured_radios(dict(config, active_robot_ids=TEAM))
    config['radios'].update(extra['radios'])
    assert configured_radios(dict(config, active_robot_ids=TEAM))[2] == tuple(TEAM)
    assert configured_radios(dict(config, active_robot_ids=['robot4']))[2] == ('robot4',)
    for wrong in (['robot2', 'robot1'], ['robot1', 'robot3'], ['robot1', 'robot2', 'robot4'], [], ['base'], 'robot1'):
        with pytest.raises(ContractError):
            configured_radios(dict(config, active_robot_ids=wrong))


@pytest.mark.parametrize('count,names', [(3, None), (4, '[robot1, robot2, robot3, robot4]')])
def test_the_radio_simulation_gets_the_roster(count, names):
    out = L.elements(os.path.join(ROS1, 'skid_rf_sim', 'launch', 'observation.launch'), {'robot_count': count}, {})
    assert [a['text'] for p, a in out if a.get('param') == 'active_robot_ids'] == ([names] if names else [])
    assert [a['file'] for p, a in out if 'radio_robot4' in a.get('file', '')] == (
        ['/skid_rf_sim/config/radio_robot4.yaml'] if count == 4 else [])


def test_the_crop_uses_no_other_robots_size():
    assert crop.platform_of('robot4', {'SKID_R4_PLATFORM': 'anymal_c'}) == 'anymal_c'
    assert crop.platform_of('robot2', {}) == 'scout'   # as the launch files take an unset robot 1-3
    with pytest.raises(ValueError, match='SKID_R4_PLATFORM'):
        crop.platform_of('robot4', {})
    for call in (lambda: crop.platform_of('robot4', {'SKID_R4_PLATFORM': 'go2'}),
                 lambda: crop.volume('go2', (0, 0, 0), 0.0, 0.0), lambda: crop.in_own_box(None, 'go2', (0, 0, 0))):
        with pytest.raises(ValueError, match='go2'):
            call()


def test_the_viewer_shows_robot4():
    assert len({colors.robot_color(r) for r in TEAM} | {colors.GROUP_COLOR, colors.FALLBACK}) == 6
    path = os.path.join(ROS1, 'skid_rerun', 'launch', 'rerun.launch')
    for count, fleet in ((3, None), (4, 'heterogeneous_four')):
        out = L.elements(path, {'scenario': 'campus', 'robot_count': count}, run_env(fleet))
        assert [a['text'] for p, a in out if a.get('param') == 'robots'] == [str(TEAM[:count])]
        kinds = {a['name'][10:]: a['value'] for p, a in out if a.get('name', '').startswith('platforms/')}
        maps = {a['name'][15:]: a['value'] for p, a in out if a.get('name', '').startswith('traversability/')}
        assert sorted(kinds) == sorted(maps) == TEAM[:count]
        if count == 4:
            assert kinds['robot4'] == 'scout' and maps['robot4'] == maps['robot1'] == 'cute'


def test_the_fence_covers_every_robot_of_the_team():
    for fleet, team in ((None, TEAM[:3]), ('heterogeneous_four', TEAM)):
        for fence in ('off', 'on'):
            out = campus(dict(run_env(fleet), SKID_SCENE_FENCE=fence))
            frames = [a['value'] for p, a in out if p.endswith('node[scene_fence]/param[frame]')]
            assert frames == (['%s/map' % r for r in team] if fence == 'on' else [])


def test_the_first_auction_option_reaches_every_coop_node_and_is_absent_by_default():
    path, given = os.path.join(INCLUDE, 'skid_robot.launch'), {'robot': 'robot4', 'index': '4', 'mates': 'robot1,robot2,robot3', 'log_dir': '/run'}
    for value, want in ((None, []), ('off', []), ('on', ['true'])):
        env = dict(run_env('heterogeneous_four'), SKID_GB_COOP='on', SKID_COOP_CBBA='on', **({'SKID_COOP_FIRST_AUCTION_WHOLE_TEAM': value} if value else {}))
        out = L.elements(path, given, env)
        assert any('node[coop_node]' in p for p, _ in out)
        assert [a['value'] for p, a in out if p.endswith('param[first_auction_whole_team]')] == want
