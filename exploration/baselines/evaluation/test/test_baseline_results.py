"""baseline_results.py on made-up run folders (the made run of exploration/evaluation/test, changed for each case).

    SKID_EVALUATION_DIR=<exploration/evaluation> python3 -m pytest -p no:cacheprovider exploration/baselines/evaluation/test

exploration/evaluation is in the repository from 3929accd on; in a tree that has it the variable is not needed."""
import json
import os
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
EVALUATION = os.environ.get('SKID_EVALUATION_DIR') or os.path.join(HERE, '..', '..', '..', 'evaluation')
assert os.path.exists(os.path.join(EVALUATION, 'test', 'made_run.py')), \
    'exploration/evaluation is not at %s: set SKID_EVALUATION_DIR (the folder is in the repository from 3929accd on)' % EVALUATION
sys.path[:0] = [os.path.join(HERE, '..'), os.path.join(EVALUATION, 'test')]
import baseline_results as B  # noqa: E402
from made_run import ANCHOR, Made, ROBOTS  # noqa: E402

E = B.evaluation(EVALUATION)
FENCE = [[-200., -200.], [200., -200.], [200., 200.], [-200., 200.]]


def goal(t, far=True, own=(0., 0., 0.)):
    """a goal 5 m ahead of the robot's own pose, or on it"""
    return dict(event='waypoint', sim_s=float(t), wp=[own[0] + (5. if far else 0.), own[1], own[2]], pose=list(own) + [0.])


def with_goals(made, until=None, robots=ROBOTS):
    """every robot gets a far goal once a second from 20 s on (until: {robot: the last second with a goal})"""
    for r in robots:
        made.planner[r] = [goal(t) for t in range(20, int((until or {}).get(r, made.end)) + 1)]
    return made


def collect(made, fence=None, tmp=None, **options):
    if fence is not None:
        path = os.path.join(str(tmp), 'fence.yaml')
        with open(path, 'w') as f:
            f.write('keep_in: %s\n' % json.dumps(fence))
        options['fence'] = path
    run = made.run()
    return run, B.collect(E, run, dict(dict(length_s=1000., mesh=None, map=None, fence=None), **options))


def test_our_run_is_ours_and_nothing_stands(tmp_path):
    run, A = collect(with_goals(Made(tmp_path)))
    assert A['method'] == 'ours' and A['frames'] == 'merge' and A['as_long_as_needed']
    for r in ROBOTS:
        s = A['standing'][r]
        assert s['first_goal_s'] == 20. and not s['with_goal'] and not s['without_goal'] and not s['at_the_end']
    assert A['valid']['environment_programs_died'] == [] and A['method_programs_died'] == []
    assert all(abs(A['distance_m'][r] - .5 * (run.end - B.DROP_S)) < 5 for r in ROBOTS)      # circles at 0.5 m/s


def test_standing_with_a_goal_and_without_one(tmp_path):
    made = with_goals(Made(tmp_path), until=dict(robot2=499))
    made.stop('robot1', 300, 400)      # stands for 100 s while it is given goals
    made.stop('robot2', 500, 1010)     # its planner gave the last goal at 499 s, then it stands to the end
    _, A = collect(made)
    one, two = A['standing']['robot1'], A['standing']['robot2']
    assert 95 <= len(one['with_goal']) <= 101 and not one['without_goal'] and not one['at_the_end']
    assert len(two['with_goal']) <= B.GOAL_AGE_S + 1 and 500 <= len(two['without_goal']) <= 511 and two['at_the_end']
    assert not A['standing']['robot3']['with_goal'] and not A['standing']['robot3']['without_goal']


def test_a_goal_on_the_robot_is_no_goal(tmp_path):
    made = with_goals(Made(tmp_path))
    made.planner['robot1'] = [goal(t, far=t < 300) for t in range(20, 1011)]
    made.stop('robot1', 300, 400)
    _, A = collect(made)
    s = A['standing']['robot1']
    assert not s['with_goal'] and 95 <= len(s['without_goal']) <= 101


def test_standing_before_the_first_goal_does_not_count(tmp_path):
    made = Made(tmp_path)
    made.planner['robot1'] = [goal(t) for t in range(200, 1011)]
    made.stop('robot1', 50, 150)
    _, A = collect(made)
    s = A['standing']['robot1']
    assert s['first_goal_s'] == 200. and not s['with_goal'] and not s['without_goal']
    assert A['standing']['robot2'] is None        # the made run's planner log has no goal with a place


def test_heha_goals_come_from_its_bridge_log(tmp_path):
    made = Made(tmp_path)
    made.add('scene_profile_env.txt', 'SKID_R1_PLANNER=heha\nSKID_R2_PLANNER=heha\nSKID_R3_PLANNER=gbplanner\nSKID_HEHA_FRAMES=gt\n'
                                      'SKID_HEHA_TEAM=robot1,robot2\nSKID_HEHA_SERVER=robot1\nSKID_HEHA_LINK=relay\n')
    for r in ('robot1', 'robot2'):
        made.planner[r] = None
        made.write('%s_heha_bridge.jsonl' % r, ''.join(json.dumps(dict(goal(t), source='team')) + '\n' for t in range(30, 1011)))
    made.stop('robot2', 600, 650)
    made.write('link_log.csv', 't,src,dst,name,bytes,delivered\n10,robot2,robot1,heha_scan_to_robot1,1000,1\n11,robot2,robot1,heha_scan_to_robot1,1000,0\n'
                               '12,robot1,robot2,heha_wp_to_robot2,50,1\n13,robot2,robot3,keyframe,300,1\n')
    run, A = collect(made)
    assert A['method'] == 'heha' and A['frames'] == 'gt' and A['planners'] == dict(robot1='heha', robot2='heha', robot3='gbplanner')
    assert A['standing']['robot1']['first_goal_s'] == 30. and 45 <= len(A['standing']['robot2']['with_goal']) <= 51
    assert A['standing']['robot3'] is None
    assert A['rows']['registrations'] == [] and A['frames_between'] is None          # the frames are given: nothing to judge
    assert A['exchanged'] == [('ANYmal and the server Scout: scans up, goals down', True)]
    assert A['link']['link_log.csv']['heha_scan_to_robot1'] == [2, 2000, 1, 1000]
    text = []
    B.say(E, run, A, text.append)
    text = '\n'.join(text)
    assert 'baseline HEHA' in text and 'do not apply, the frames are given (gt)' in text and 'this run has none' in text
    assert "the method's own (heha_odom_to_, heha_scan_to_, heha_wp_to_): 0.0 MB sent" in text


def test_heha_without_goals_back_is_named(tmp_path):
    made = Made(tmp_path)
    made.add('scene_profile_env.txt', 'SKID_R1_PLANNER=heha\nSKID_R2_PLANNER=heha\nSKID_HEHA_TEAM=robot1,robot2\nSKID_HEHA_SERVER=robot1\n')
    made.write('link_log.csv', 't,src,dst,name,bytes,delivered\n10,robot2,robot1,heha_scan_to_robot1,1000,1\n12,robot1,robot2,heha_wp_to_robot2,50,0\n')
    _, A = collect(made)
    assert A['exchanged'] == [('ANYmal and the server Scout: scans up, goals down', False)]


def test_the_ideal_link_has_its_own_log(tmp_path):
    made = Made(tmp_path)
    made.add('scene_profile_env.txt', 'SKID_R1_PLANNER=heha\nSKID_R2_PLANNER=heha\nSKID_HEHA_TEAM=robot1,robot2\nSKID_HEHA_SERVER=robot1\nSKID_HEHA_LINK=ideal\n')
    made.write('heha_link_log.csv', 't,src,dst,name,bytes,delivered\n10,robot2,robot1,heha_scan_to_robot1,1000,1\n12,robot1,robot2,heha_wp_to_robot2,50,1\n')
    run, A = collect(made)
    assert A['exchanged'][0][1] and A['link']['heha_link_log.csv']['heha_wp_to_robot2'] == [1, 50, 1, 50]
    text = []
    B.say(E, run, A, text.append)
    assert any('a lower bound' in x for x in text)


def test_mgg_needs_its_graphs_both_ways(tmp_path):
    made = Made(tmp_path)
    made.add('scene_profile_env.txt', 'SKID_R1_PLANNER=mgg\nSKID_R2_PLANNER=mgg\nSKID_MGG_ROBOTS=robot1,robot2\nSKID_MGG_FRAMES=merge\n')
    made.write('link_log.csv', 't,src,dst,name,bytes,delivered\n10,robot1,robot2,mgg_graph,4000,1\n11,robot2,robot1,mgg_graph,4000,0\n')
    _, A = collect(made)
    assert A['method'] == 'mgg' and A['frames'] == 'merge'
    assert A['exchanged'] == [('Scout to ANYmal: mgg_graph', True), ('ANYmal to Scout: mgg_graph', False)]
    assert A['rows']['registrations'][0]['answer'] == 'yes'          # our merging runs beside it: judged as in our run


def test_frames_between_robots_from_the_first_frame_held(tmp_path):
    made = Made(tmp_path)
    for r in ROBOTS:       # robot1 never holds robot3
        made.fusion[r] = [dict(event='frames', replay_time=t, frames={q: made.frame(r, q) for q in ROBOTS if q != r and (r, q) != ('robot1', 'robot3')}) for t in (300., 700.)]
    _, A = collect(made)
    F = A['frames_between']
    assert F['robot1 robot3'] is None
    assert F['robot1 robot2']['first_s'] == 300. and F['robot1 robot2']['largest_m'] < .01
    made2 = Made(tmp_path / 'two')
    for r in ROBOTS:       # the frame of robot2 in robot1's is 3 m off from 700 s on
        wrong = lambda q, t: [a + (3. if (r, q, t) == ('robot1', 'robot2', 700.) else 0.) for a in made2.frame(r, q)[:1]] + made2.frame(r, q)[1:]
        made2.fusion[r] = [dict(event='frames', replay_time=t, frames={q: wrong(q, t) for q in ROBOTS if q != r}) for t in (300., 700.)]
    _, A2 = collect(made2)
    f = A2['frames_between']['robot1 robot2']
    assert abs(f['largest_m'] - 3.) < .01 and f['largest_at_s'] >= 700. and abs(f['at_the_end_m'] - 3.) < .01
    assert f['median_m'] < .01          # right at 40 of the 71 looks


def test_goals_outside_the_border_are_counted(tmp_path):
    made = with_goals(Made(tmp_path))
    # robot1's odometry begins at its LiDAR's first place; a goal 300 m east of it is outside the 200 m box
    made.planner['robot1'] += [dict(goal(900), wp=[300., 0., 0.]), dict(goal(901), wp=[300., 0., 0.])]
    _, A = collect(made, fence=FENCE, tmp=tmp_path)
    assert A['goals_outside']['robot1'][0] == 2 and A['goals_outside']['robot2'][0] == 0
    assert [x['answer'] for x in A['rows']['border']] == ['yes'] * 3
    assert ANCHOR[0] < 200


def test_a_dead_planner_is_a_result_and_a_dead_driver_is_not(tmp_path):
    made = with_goals(Made(tmp_path))
    made.add('launch.log', '[robot1/mggplanner_node-12] process has died [pid 1, exit code -11]\n[robot2/pointcloud_to_laserscan-3] process has died [pid 2]\n'
                           '[heha/planner_node-4] process has died [pid 3]\n')
    _, A = collect(made)
    assert A['method_programs_died'] == ['heha/planner_node-4', 'robot1/mggplanner_node-12']
    assert A['valid']['environment_programs_died'] == ['robot2/pointcloud_to_laserscan-3']


def test_a_required_planner_that_died_is_a_result(tmp_path):
    # the lines of an M-TARE run whose planner ended by itself
    made = with_goals(Made(tmp_path))
    made.add('launch.log', '\x1b[31m' + '=' * 80 + 'REQUIRED process [robot2/mtare/sensor_coverage_planner/tare_planner_node-54] has died!\n'
                           'process has died [pid 1089, exit code 1, cmd /a/tare_planner_node]\nInitiating shutdown!\n')
    _, A = collect(made)
    assert A['method_programs_died'] == ['robot2/mtare/sensor_coverage_planner/tare_planner_node-54']
    assert A['valid']['environment_programs_died'] == []


def test_a_short_run_is_said_to_be_short(tmp_path):
    run, A = collect(with_goals(Made(tmp_path, end=400.)))
    assert not A['as_long_as_needed']
    text = []
    B.say(E, run, A, text.append)
    assert any('SHORTER THAN ASKED' in x for x in text)


def test_the_fourteen_lines_of_our_run_are_judge_runs_own(tmp_path, capsys):
    run = with_goals(Made(tmp_path)).run()
    options = dict(length_s=1000., mesh=None, map=None, fence=None)
    theirs = []
    code = E['judge_run'].report(E['judge'].judge(run, options), 'gazebo', theirs.append)
    mine = []
    assert B.lines_of_ours(E, run, options, mine.append) == code
    assert mine == theirs and len(mine) > 14


def test_the_command_line(tmp_path, capsys):
    with_goals(Made(tmp_path)).run()
    out = os.path.join(str(tmp_path), 'out.json')
    assert B.main([str(tmp_path), '--evaluation', EVALUATION, '--json', out]) == 0
    text = capsys.readouterr().out
    assert text.startswith('Scout, ANYmal, drone in campus, our method') and '2. Results (the same for every method)' in text
    assert json.load(open(out))['method'] == 'ours'
    made = Made(tmp_path / 'heha')
    made.add('scene_profile_env.txt', 'SKID_R1_PLANNER=heha\n')
    made.run()
    assert B.main([str(tmp_path / 'heha'), '--evaluation', EVALUATION, '--lines']) == 2
    assert 'not a baseline' in capsys.readouterr().out
    os.remove(os.path.join(str(tmp_path), 'exit_reason.txt'))
    assert B.main([str(tmp_path), '--evaluation', EVALUATION]) == 2


def tare_run(tmp_path, team, extra='', goal_xy=(5., 0.), first=20):
    """robot1 and robot2 with TARE's planner name and the family's own record of waypoints, one a second"""
    made = Made(tmp_path)
    made.add('scene_profile_env.txt', 'SKID_PLANNER=tare\nSKID_R1_PLANNER=tare\nSKID_R2_PLANNER=tare\nSKID_R3_PLANNER=gbplanner\n'
             'SKID_BASELINE_TEAM=%s\n%s' % (team, extra))
    for r in ('robot1', 'robot2'):
        made.planner[r] = None
        made.write('%s_lookahead.jsonl' % r, ''.join(json.dumps(dict(t=float(t), robot=[0., 0.], lookahead=[3., 0.], waypoint=list(goal_xy),
                                                                     planner='x')) + '\n' for t in range(first, 1011)))
    return made


RELAY = 'SKID_BASELINE_TEAM_LINK=relay\nSKID_BASELINE_TEAM_ROBOTS=robot1,robot2\n'


def test_the_tare_family_by_its_team_setting(tmp_path):
    for i, (team, words) in enumerate((('off', 'baseline TARE (each robot alone)'), ('mtare', 'baseline M-TARE'), ('muitare', 'baseline MUI-TARE'))):
        run, A = collect(tare_run(tmp_path / str(i), team))
        said = []
        B.say(E, run, A, said.append)
        assert A['method'] == ('tare' if team == 'off' else team) and words in said[0]
        assert not any('never had a goal' in x for x in said if 'Scout' in x or 'ANYmal' in x)


def test_tare_family_standing_uses_its_own_goals(tmp_path):
    made = tare_run(tmp_path, 'mtare', first=30)
    made.stop('robot1', 300, 400)
    _, A = collect(made)
    s = A['standing']['robot1']
    assert s['first_goal_s'] == 30. and not s['without_goal'] and 85 <= len(s['with_goal']) <= 101


def test_tare_family_exchange(tmp_path):
    head = 't,src,dst,name,bytes,delivered\n'
    made = tare_run(tmp_path / 'm', 'mtare', RELAY)
    made.write('link_log.csv', head + ''.join('10,%s,%s,%s,40,%d\n' % (a, b, n, ok) for a, b, n, ok in (
        ('robot1', 'robot2', 'mtare_position', 1), ('robot2', 'robot1', 'mtare_position', 1),
        ('robot1', 'robot2', 'mtare_exploration_info', 1), ('robot2', 'robot1', 'mtare_exploration_info', 0))))
    assert [ok for _, ok in collect(made)[1]['exchanged']] == [True, True, False, True]
    made = tare_run(tmp_path / 'u', 'muitare', RELAY + 'SKID_BASELINE_TEAM_SERVER=robot1\n')
    made.write('link_log.csv', head + '10,robot2,robot1,muitare_state_to_robot1,40,1\n11,robot1,robot2,muitare_active_to_robot2,40,1\n')
    assert [ok for _, ok in collect(made)[1]['exchanged']] == [True]
    made = tare_run(tmp_path / 'i', 'mtare', 'SKID_BASELINE_TEAM_LINK=ideal\nSKID_BASELINE_TEAM_ROBOTS=robot1,robot2\n')
    made.write('link_log.csv', head + '10,robot1,robot2,keyframe,40,1\n')
    run, A = collect(made)
    said = []
    B.say(E, run, A, said.append)
    assert A['exchanged'] == [] and any('nothing of it goes over the link' in x for x in said)


def test_mtare_goals_are_in_the_scene_frame(tmp_path):
    """the same point of the scene, outside a border around robot1's start only when it is read in the right frame"""
    made = tare_run(tmp_path / 'm', 'mtare', goal_xy=(1., 1.))
    x, y = (made.run().W['robot2'] @ [0., 0., 0., 1.])[:2]
    assert max(abs(x - 1.), abs(y - 1.)) > 3., 'the made robot2 starts too near to (1, 1) for this test'
    box = [[-1., -1.], [2., -1.], [2., 2.], [-1., 2.]]
    assert collect(made, box, tmp_path)[1]['goals_outside']['robot2'][0] == 0
    assert collect(tare_run(tmp_path / 'u', 'muitare', goal_xy=(1., 1.)), box, tmp_path)[1]['goals_outside']['robot2'][0] == 991
