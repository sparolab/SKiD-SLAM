"""The launch files load, and the values that belong to this simulator win over the campus ones. Needs roslaunch and the packages."""
import os
import subprocess

import pytest
import yaml

roslaunch = pytest.importorskip('roslaunch')
import roslaunch.config  # noqa: E402
import roslaunch.xmlloader  # noqa: E402

HERC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


@pytest.fixture(scope='module')
def run(tmp_path_factory):
    root = os.path.realpath(os.path.join(HERC, '..', '..', '..'))
    out = subprocess.run(['bash', '-uc', 'ROOT=%s; source %s/settings.sh; hercules_settings >&2 || exit 1; env -0' % (root, HERC)], stdout=subprocess.PIPE, check=True).stdout.decode()
    os.environ.update(l.split('=', 1) for l in out.split('\0') if l.startswith('SKID_'))
    c = roslaunch.config.ROSLaunchConfig()
    roslaunch.xmlloader.XmlLoader(resolve_anon=False).load(os.path.join(HERC, 'launch', 'hercules_three.launch'), c, verbose=False,
                                                          argv=['log_dir:=%s' % tmp_path_factory.mktemp('log'), 'task_time_limit_s:=1', 'task_distance_limit_m:=1'])
    assert not c.config_errors
    return {k: v.value for k, v in c.params.items()}, {n.namespace + n.name: n for n in c.nodes}


def loaded(log_dir):
    c = roslaunch.config.ROSLaunchConfig()
    roslaunch.xmlloader.XmlLoader(resolve_anon=False).load(os.path.join(HERC, 'launch', 'hercules_three.launch'), c, verbose=False,
                                                          argv=['log_dir:=%s' % log_dir, 'task_time_limit_s:=1', 'task_distance_limit_m:=1'])
    return {k: v.value for k, v in c.params.items()}, [n.namespace + n.name for n in c.nodes]


@pytest.mark.parametrize('key,value', [
    ('/robot1/lio_core/mapping/extrinsic_T', [-0.19, 0.0, 0.301]), ('/robot1/world_offset_adapter/sensor_offset_z', 0.45),
    ('/robot2/world_offset_adapter/sensor_offset_z', 0.15), ('/robot3/world_offset_adapter/sensor_offset_z', 0.15),
    ('/robot3/fastlio_cloud_filter/input_topic', '/robot3/odometry_lidar/points'), ('/robot3/fastlio_cloud_filter/mount_roll_rad', 0.0),
    ('/robot3/fastlio_cloud_filter/stationary_check', 'variation'), ('/robot3/aerial_navigation/sensor_to_body_z', -0.15),
    ('/robot3/aerial_navigation/use_upper_lidar', False), ('/robot3/aerial_navigation/min_agl', 1.7),
    ('/robot3/gbplanner_aerial_bridge/min_agl', 1.7), ('/robot3/gbplanner_aerial_bridge/unknown_ground_range_m', 10.0), ('/robot3/drone_command/climb_m', 2.1),
    ('/robot2/art_nav_adapter/anymal_nav_fix', True), ('/robot2/gbplanner_robot_bridge/anymal_nav_fix', True), ('/robot2/pathFollower/maxSpeed', 0.5),
    ('/robot2/art_planner/planner/slope/max_cross_deg', 10.0), ('/robot2/art_planner/planner/slope/max_along_deg', 12.0),
    # the bodies that are kept clear of what the live scan shows: the Husky's along the local planner's path, the Go2's in the check of ART's path
    ('/robot1/localPlanner/vehicleLength', 0.99), ('/robot1/localPlanner/vehicleWidth', 0.67),
    ('/robot2/art_nav_adapter/live_own_half_length', 0.36), ('/robot2/art_nav_adapter/live_own_half_width', 0.17),
    ('/robot2/art_nav_adapter/live_half_length', 0.55), ('/robot2/art_nav_adapter/live_half_width', 0.35),
    # the functions of single robots (configs/flow.env), each at the robot that it is for: the Husky drives the local planner's path, the Go2 walks with ART
    ('/robot1/localPlanner/bodyCheckMargin', 0.1), ('/robot1/localPlanner/bodyCheckRoom', 0.3), ('/robot1/localPlanner/bodyCheckMateAhead', 4.0),
    ('/robot2/localPlanner/bodyCheckMargin', -1.0), ('/robot2/art_nav_adapter/live_obstacles', True),
    ('/robot1/gbplanner_node/PlanningParams/edge_ends_on_map', True), ('/robot2/gbplanner_node/PlanningParams/edge_ends_on_map', True),
    ('/robot1/gbplanner_node/PlanningParams/local_nav_follow_path', True),
    ('/robot3/aerial_navigation/escape_by_time_enabled', True), ('/robot3/coop_node/stuck_word', True), ('/robot3/gbplanner_aerial_bridge/stuck_lines', True),
    # limits of the map registration: the campus ones
    ('/robot1/skid_merge/pcm_max_rotation_deg', 3.3), ('/robot2/skid_intra/icp_max_fitness', 0.3), ('/robot2/skid_intra/max_loop_dist', 10.0)])
def test_value(run, key, value):
    assert run[0][key] == value


def test_the_drones_goals_of_the_goal_test_lie_in_its_height_range(run):
    """goal_test.py sends them as the file gives them, and the flight layer refuses one outside this range until the time for it is up."""
    with open(os.path.join(HERC, 'config', 'goals_wiring.yaml')) as f:
        heights = [g[2] for g in yaml.safe_load(f)['robot3']]
    low, high = (run[0]['/robot3/aerial_navigation/' + k] for k in ('min_agl', 'max_agl'))
    assert len(heights) == 10 and all(low < h < high for h in heights), (low, high, heights)


def test_every_odometry_goes_to_the_lidar_and_none_is_ground_truth(run):
    for r in (1, 2, 3):
        assert run[0]['/robot%d/fastlio/lio_odom_adapter/input_odometry_topic' % r] == '/robot%d/lio_core/odometry_lidar' % r
        assert run[0]['/robot%d/fastlio_gravity_adapter/input_odometry_is_gt' % r] is False
        assert run[0]['/robot%d/world_offset_adapter/local_origin/use_gazebo_velocity_gate' % r] is False


def test_radio_node_accepts_the_settings(run):
    source = open(os.path.join(HERC, '..', '..', 'common', 'ros1', 'skid_rf_sim', 'scripts', 'sionna_observation_node.py')).read()
    names = source.split('self.config.get("scenario") not in (')[1].split(')')[0]
    assert '"%s"' % run[0]['/sionna_observation/scenario'] in names


def test_registration_switch_is_off(run):
    assert '/robot3/registration_view' not in run[1]
    assert not [n for n, x in run[1].items() if any('registration_scan' in b for _, b in x.remap_args)]


def test_nothing_looks_ahead_or_turns_for_a_lidar_that_sees_all_round(run):
    assert run[0]['/robot2/art_nav_adapter/look_at_goal'] is False and '/robot2/start_look_around' not in run[1]


def test_only_robot1_goes_along_the_global_path_itself(run):
    assert [k for k in run[0] if k.endswith('/local_nav_follow_path')] == ['/robot1/gbplanner_node/PlanningParams/local_nav_follow_path']


def test_the_drone_switches_reach_their_nodes(run, tmp_path, monkeypatch):
    """Early braking is a map's (town, city), the way out by time and the command log are on for every map: the switches turned over change these names only."""
    braking = '/robot3/drone_command/early_braking'
    by_time = {'/robot3/aerial_navigation/escape_by_time_enabled', '/robot3/coop_node/stuck_word', '/robot3/gbplanner_aerial_bridge/stuck_lines',
               '/robot1/coop_node/stuck_word', '/robot2/coop_node/stuck_word'}   # nobody says it to those two
    node, log = '/robot3/aerial_command_log', {'/robot3/aerial_command_log/log_path', '/robot3/drone_command/sent_log'}
    assert braking not in run[0] and all(run[0][k] is True for k in by_time) and node in run[1] and run[0]['/robot3/drone_command/sent_log'] is True
    assert run[0][node + '/log_path'].endswith('/robot3_aerial_commands.jsonl')
    for k, v in (('SKID_AERIAL_EARLY_BRAKING', 'on'), ('SKID_AERIAL_ESCAPE_BY_TIME', 'off'), ('SKID_AERIAL_COMMAND_LOG', 'off')):
        monkeypatch.setenv(k, v)
    params, nodes = loaded(tmp_path)
    assert params[braking] is True and node not in nodes
    assert set(params) - set(run[0]) == {braking} and set(run[0]) - set(params) == by_time | log
    assert not [k for k in set(run[0]) & set(params) if params[k] != run[0][k] and str(tmp_path) not in str(params[k])]   # the run folder apart


def test_no_gazebo_robot(run):
    assert not [n for n, x in run[1].items() if x.package in ('gazebo_ros', 'robot_state_publisher', 'controller_manager', 'scout_gazebo_sim', 'champ_base', 'skid_tbai')
                or x.type.startswith('gt_odom') or 'gt_odom' in x.type]
