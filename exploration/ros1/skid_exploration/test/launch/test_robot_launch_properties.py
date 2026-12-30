"""robot.launch binds a function to what a robot is, not to one platform's name: the body options to the robot that drives the AEDE local planner's
path, the start turn to a walking robot whose LiDAR looks forward only. A robot is turned to a goal it has no path to only where its LiDAR looks forward
and its path follower never drives backward. ART's slope options act on the ANYmal alone, and no launch file decides by the name of the scene. Loaded
with roslaunch's own XML loader (nothing is started). Needs the built workspace on ROS_PACKAGE_PATH.

    python3 -m pytest -p no:cacheprovider test_robot_launch_properties.py   (in this folder)
"""
import importlib.util
import os
import sys

import pytest
import yaml

sys.dont_write_bytecode = True
roslaunch = pytest.importorskip('roslaunch')
import roslaunch.config  # noqa: E402
import roslaunch.xmlloader  # noqa: E402

HERE = os.path.dirname(os.path.realpath(__file__))
EXPLORATION = os.path.join(HERE, '..', '..', '..', '..')
HARDWARE = os.path.join(HERE, '..', '..', '..', 'skid_hardware', 'config')
BODY = {'SKID_SCOUT_BODY_CHECK_M': '0.10', 'SKID_SCOUT_BODY_ROOM_M': '0.3', 'SKID_SCOUT_MATE_AHEAD_S': '4'}
TURN = {'SKID_ANYMAL_START_LOOK_AROUND': 'on'}
SLOPE = {'SKID_ART_SLOPE_CROSS_DEG': '13', 'SKID_ART_SLOPE_ALONG_DEG': '14', 'SKID_ART_SLOPE_FIT_RADIUS_M': '0.8', 'SKID_ART_SLOPE_START_FREE_MAX_DEG': '16'}
WALKER = {'SKID_R2_NAV': 'art', 'SKID_ANYMAL_CONTROLLER': 'tbai', 'SKID_R2_PLANNER': 'gbplanner'}


def load(monkeypatch, robot, platform, lidar, env, scenario='campus'):
    for k in [k for k in os.environ if k.startswith('SKID_') and k not in ('SKID_WS', 'SKID_ASSETS_DIR')]:
        monkeypatch.delenv(k)
    for k, v in dict({'SKID_DRONE_MODE': 'aerial'}, **env).items():
        monkeypatch.setenv(k, v)
    cfg = roslaunch.config.ROSLaunchConfig()
    roslaunch.xmlloader.XmlLoader(resolve_anon=False).load(os.path.join(HERE, '..', '..', 'launch', 'include', 'robot.launch'), cfg, verbose=False, argv=[
        'robot:=' + robot, 'platform:=' + platform, 'lidar_type:=' + lidar, 'scenario:=' + scenario, 'log_dir:=/tmp/properties_test', 'gazebo_seed:=1', 'hardware:=false'])
    return {k: v.value for k, v in cfg.params.items()}, {n.namespace + n.name for n in cfg.nodes}


@pytest.mark.parametrize('robot,platform,lidar,env,driven', [
    ('robot1', 'scout', 'os1', {}, True), ('robot1', 'hercules_husky', 'os1', {}, True), ('robot1', 'husky', 'avia', {}, True),
    ('robot1', 'scout', 'os1', {'SKID_R1_NAV': 'art'}, False),
    ('robot2', 'anymal_c', 'avia', WALKER, False), ('robot2', 'hercules_go2', 'mid360', WALKER, False), ('robot2', 'anymal_c', 'avia', {}, True)])
def test_the_body_options_reach_the_robot_that_drives_the_local_planners_path(monkeypatch, robot, platform, lidar, env, driven):
    names = ['/%s/localPlanner/%s' % (robot, k) for k in ('bodyCheckMargin', 'bodyCheckRoom', 'bodyCheckMateAhead')]
    params, _ = load(monkeypatch, robot, platform, lidar, dict(env, **BODY))
    assert [params[k] for k in names] == ([0.1, 0.3, 4.0] if driven else [-1.0] * 3)
    # the body that is moved along the path is this platform's own
    size = yaml.safe_load(open(os.path.join(HARDWARE, 'navigation', platform + '.yaml')))['localPlanner']
    assert [params['/%s/localPlanner/%s' % (robot, k)] for k in ('vehicleLength', 'vehicleWidth')] == [size['vehicleLength'], size['vehicleWidth']]
    params, _ = load(monkeypatch, robot, platform, lidar, dict(env, **{k: '' for k in BODY}))
    assert [params[k] for k in names] == [-1.0] * 3


def test_the_huskys_body_is_its_own(monkeypatch):
    params, _ = load(monkeypatch, 'robot1', 'hercules_husky', 'os1', BODY)
    assert (params['/robot1/localPlanner/vehicleLength'], params['/robot1/localPlanner/vehicleWidth']) == (0.99, 0.67)


def test_the_drone_has_no_body_options(monkeypatch):
    params, _ = load(monkeypatch, 'robot3', 'drone', 'mid360', dict(BODY, SKID_R3_PLANNER='gbplanner'))
    assert not [k for k, v in params.items() if 'bodyCheck' in k and v != -1.0]


@pytest.mark.parametrize('robot,platform,lidar,env,turns', [
    ('robot2', 'anymal_c', 'avia', WALKER, True), ('robot2', 'anymal_c', 'avia', {}, True), ('robot2', 'go1', 'avia', {}, True),
    ('robot2', 'anymal_c', 'os1', WALKER, False), ('robot2', 'hercules_go2', 'mid360', WALKER, False),     # these see all round
    ('robot1', 'scout', 'os1', {}, False), ('robot1', 'husky', 'avia', {}, False), ('robot3', 'drone', 'mid360', {}, False)])
def test_the_start_turn_is_for_a_walking_robot_that_sees_forward_only(monkeypatch, robot, platform, lidar, env, turns):
    params, nodes = load(monkeypatch, robot, platform, lidar, dict(env, **TURN))
    assert ('/%s/start_look_around' % robot in nodes) is turns
    if platform != 'drone':   # with the turn the velocity bridge reads the turn's output
        assert params['/%s/cmd_vel_bridge/input_topic' % robot] == '/%s/cmd_vel_stamped%s' % (robot, '_look_around' if turns else '')
    for value in ({}, {'SKID_ANYMAL_START_LOOK_AROUND': 'off'}):
        assert '/%s/start_look_around' % robot not in load(monkeypatch, robot, platform, lidar, dict(env, **value))[1]


@pytest.mark.parametrize('platform,lidar,turned', [
    ('anymal_c', 'avia', True), ('husky', 'avia', True), ('scout', 'avia', False),                          # the Scout drives both ways
    ('anymal_c', 'os1', False), ('husky', 'os1', False), ('scout', 'os1', False), ('hercules_go2', 'mid360', False)])
def test_only_a_robot_that_never_drives_backward_is_turned_to_look(monkeypatch, platform, lidar, turned):
    # the look to a goal behind the robot is a short path that begins behind it: a follower that may drive backward follows it backward, unseen
    for value in ({}, {'SKID_ART_LOOK_FIRST': 'on'}):
        params, _ = load(monkeypatch, 'robot2', platform, lidar, dict(WALKER, **value))
        assert params['/robot2/art_nav_adapter/look_at_goal'] is turned
        assert not (turned and params['/robot2/pathFollower/twoWayDrive'])


def test_room_to_turn_is_off_unless_asked_for_and_knows_the_legs_of_the_robot(monkeypatch):
    own = lambda env: load(monkeypatch, 'robot2', 'anymal_c', 'avia', dict(WALKER, **env))[0]
    legs = lambda p: [p['/robot2/art_nav_adapter/legs_' + k] for k in ('front_m', 'back_m', 'half_width_m')]
    assert own({})['/robot2/art_nav_adapter/turn_room'] is False
    assert own({'SKID_ART_TURN_ROOM': 'on'})['/robot2/art_nav_adapter/turn_room'] is True
    assert legs(own({})) in ([0.60, 0.60, 0.327], [0.543, 0.576, 0.336])
    assert legs(own({'SKID_R2_ROBOT': 'anymal_d'})) == [0.543, 0.576, 0.336]
    # the Go2 has a LiDAR that sees all round and no box here: the adapter does not use the option there, with a line in the log
    go2 = load(monkeypatch, 'robot2', 'hercules_go2', 'mid360', dict(WALKER, SKID_ART_TURN_ROOM='on'))[0]
    assert '/robot2/art_nav_adapter/legs_front_m' not in go2 and go2['/robot2/art_nav_adapter/look_at_goal'] is False


def limits(params):
    return [params.get('/robot2/art_planner/planner/slope/' + k) for k in ('max_cross_deg', 'max_along_deg', 'fit_radius_m', 'start_free_max_deg')]


@pytest.mark.parametrize('platform,lidar', [('hercules_go2', 'mid360'), ('scout', 'os1'), ('husky', 'avia')])
def test_the_slope_options_are_the_anymals(monkeypatch, platform, lidar):
    assert limits(load(monkeypatch, 'robot2', 'anymal_c', 'avia', WALKER)[0]) == [10.0, 12.0, 0.75, 15.0]
    assert limits(load(monkeypatch, 'robot2', 'anymal_c', 'avia', dict(WALKER, **SLOPE))[0]) == [13.0, 14.0, 0.8, 16.0]
    own = limits(load(monkeypatch, 'robot2', platform, lidar, WALKER)[0])
    assert limits(load(monkeypatch, 'robot2', platform, lidar, dict(WALKER, **SLOPE))[0]) == own
    if platform == 'hercules_go2':
        assert own == [10.0, 12.0, 0.75, 15.0]                  # its file, equal to the ANYmal's by its own measurement


def boxes(monkeypatch, scenario, env):
    g = load(monkeypatch, 'robot1', 'scout', 'os1', dict(env, SKID_R1_PLANNER='cute'), scenario)[0]
    a = load(monkeypatch, 'robot3', 'drone', 'mid360', dict(env, SKID_R3_PLANNER='gbplanner'), scenario)[0]
    return [d[r + '/gbplanner_node/BoundedSpaceParams/Global/' + k] for d, r in ((g, '/robot1'), (a, '/robot3')) for k in ('min_val', 'max_val')]


@pytest.mark.parametrize('scenario', ['campus', 'mine', 'tunnel', 'hercules_town'])
def test_the_planning_box_comes_from_the_settings_and_not_from_the_scenes_name(monkeypatch, scenario):
    assert boxes(monkeypatch, scenario, {}) == [[-1000.0, -1000.0, -30.0], [1000.0, 1000.0, 30.0], [-1000.0, -1000.0, -10.0], [1000.0, 1000.0, 10.0]]
    given = {'SKID_GB_BOUND_XY': '460', 'SKID_GB_BOUND_Z': '65', 'SKID_GB_AERIAL_Z_MIN': '-6', 'SKID_GB_AERIAL_Z_MAX': '8'}
    assert boxes(monkeypatch, scenario, given) == [[-460.0, -460.0, -65.0], [460.0, 460.0, 65.0], [-460.0, -460.0, -6.0], [460.0, 460.0, 8.0]]


def test_no_launch_file_decides_by_the_scenes_name():
    files = [os.path.join(top, n) for top, _, names in os.walk(EXPLORATION) for n in names if n.endswith('.launch') and '/thirdparty/' not in top]
    assert len(files) > 20
    assert not [f for f in files if "arg('scenario')" in open(f).read() or 'arg("scenario")' in open(f).read()]


def scene_settings(scene, **env):
    path = os.path.join(HERE, '..', '..', 'scripts', 'load_scene_profile.py')
    spec = importlib.util.spec_from_file_location('load_scene_profile', path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    p = m.load_profile(scene, dict({'SKID_PLANNER': 'gbplanner', 'SKID_R3_PLANNER': 'gbplanner', 'SKID_DRONE_MODE': 'aerial'}, **env))
    return [p.get(k) for k in ('SKID_GB_BOUND_XY', 'SKID_GB_BOUND_Z', 'SKID_GB_AERIAL_Z_MIN', 'SKID_GB_AERIAL_Z_MAX')]


def test_a_scenes_box_is_in_its_own_file():
    assert scene_settings('campus') == [460, 65, -6, 8]
    assert scene_settings('mine') == [335, 20, -20, 20]
    assert scene_settings('tunnel') == scene_settings('indoor') == [None] * 4                       # their run profile's, else the launch files' +-1000 m
    assert scene_settings('campus', SKID_REFERENCE_SCENE='mine') == [460, 65, -6, 8]                # the settings of another scene, the place stays
