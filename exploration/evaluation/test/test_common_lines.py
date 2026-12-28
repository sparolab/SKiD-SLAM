"""The programs of common/ on made-up records: one run that passes, one that fails its line, one with the record missing."""
import math

import pytest
from made_run import Made, answers

import corrected
import health
import records
import registrations
import standing
import team

OPT = dict(length_s=1000)
ANCHOR = (4., -12.)


@pytest.fixture
def made(tmp_path):
    return Made(tmp_path)


def test_gathering_passes(made):
    rows = team.judge(made.run(), OPT, ANCHOR)
    assert [answers(rows, n) for n in (2, 5, 6)] == [['yes'], ['yes'], ['yes']]


def test_a_robot_that_never_joins(made):
    made.cbba['robot3'] = [e for e in made.cbba['robot3'] if e['event'] == 'state']
    made.radio['robot3'] = [e for e in made.radio['robot3'] if e['event'] == 'state']
    for d in made.gt:
        d['gt']['robot3'][0] += 100.
    rows = team.judge(made.run(), OPT, ANCHOR)
    assert answers(rows, 2) == ['no'] and answers(rows, 5) == ['no']


def test_an_auction_before_the_whole_team(made):
    made.cbba['robot1'].insert(0, dict(event='round', stamp_s=100., data=dict(round=1, reason='x')))
    assert answers(team.judge(made.run(), OPT, ANCHOR), 5) == ['no']


def test_two_first_auctions(made):
    made.cbba['robot2'][1]['data']['round'] = 2
    assert answers(team.judge(made.run(), OPT, ANCHOR), 5) == ['no']


def test_the_first_auction_40_s_after_the_team(made):
    for r, t in (('robot1', 279.), ('robot2', 279.), ('robot3', 279.)):
        made.cbba[r][1]['stamp_s'] = t
    assert answers(team.judge(made.run(), OPT, ANCHOR), 5) == ['yes']
    made.cbba['robot3'][1]['stamp_s'] = 280.
    assert answers(team.judge(made.run(), OPT, ANCHOR), 5) == ['no']


def test_a_robot_leaves_the_anchor_early(made):
    made.radio['robot2'].append(dict(event='wait_release', sim_s=150., cause='timeout'))
    assert answers(team.judge(made.run(), OPT, ANCHOR), 6) == ['no']


def test_gathering_without_its_records(made):
    made.radio['robot2'] = None
    rows = records.tried((2, 5, 6), lambda: team.judge(made.run(), OPT, ANCHOR))
    assert [x['answer'] for x in rows] == ['not shown'] * 3 and 'robot2_rssi_inlet.jsonl' in rows[0]['note']


def test_a_short_run_does_not_fail_for_what_has_not_happened_yet(tmp_path):
    made = Made(tmp_path, end=200.)
    for r in made.cbba:
        made.cbba[r] = [dict(event='state', stamp_s=10., data=dict(key=''))]
        made.radio[r] = [dict(event='state', sim_s=10.)]
    for d in made.gt:
        d['gt']['robot3'][0] += 100.
    rows = team.judge(made.run(), OPT, ANCHOR)
    assert answers(rows, 2) == ['not shown'] and answers(rows, 5) == ['not shown']


def test_border(made):
    run = made.run()
    assert answers(team.inside(run, [[-50, -50], [100, -50], [100, 50], [-50, 50]]), 14) == ['yes'] * 3
    assert answers(team.inside(run, [[-50, -50], [20, -50], [20, 50], [-50, 50]]), 14) == ['yes', 'yes', 'no']


def test_registrations(made):
    assert answers(registrations.judge(made.run(), OPT), 3) == ['yes']


@pytest.mark.parametrize('shift,answer', [(1.9, 'yes'), (2.0, 'no'), (2.1, 'no')])
def test_a_wrong_registration(made, shift, answer):
    made.events['robot2'][0]['T'] = [list(x) for x in made.events['robot2'][0]['T']]
    made.events['robot2'][0]['T'][0][3] += shift
    run = made.run()
    error = max(x['error'] for x in registrations.crosses(run))
    assert error == 2. if shift == 2. else abs(error - shift) < 1e-9      # exactly 2 m is a no
    assert answers(registrations.judge(run, OPT), 3) == [answer]


def test_a_wrong_registration_that_no_graph_was_given(made):
    made.events['robot2'].append(dict(made.events['robot2'][0], cross_id=1, T=[[1, 0, 0, 500.], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]))
    made.fusion['robot2'].append(dict(event='cross_dropped', cross_id=1, reason='refused'))
    assert answers(registrations.judge(made.run(), OPT), 3) == ['yes']


def test_registrations_without_records_or_without_any(made):
    for r in made.fusion:
        made.fusion[r] = [e for e in made.fusion[r] if e['event'] == 'frames']
    assert answers(registrations.judge(made.run(), OPT), 3) == ['not shown']
    made.drop('skid_merge/fusion_robot1.jsonl')
    made.fusion['robot1'] = None
    assert answers(records.tried(3, registrations.judge, made.run(), OPT), 3) == ['not shown']


def test_corrected_position(made):
    for d in made.gt:                        # the odometry of robot1 drifts to 3 m, and from 500 s on a correction takes it back
        if d['t'] > 400:
            d['lio']['robot1'][0] += 3.
    move = lambda x: [[1, 0, 0, x], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    made.events['robot1'].append(dict(event='intra_correction', replay_time=400.2, T_map_odom_latest=move(-3.)))
    assert answers(corrected.judge(made.run(), OPT), 11) == ['yes'] * 3
    made.events['robot1'][-1]['replay_time'] = 500.
    rows = corrected.judge(made.run(), OPT)
    assert answers(rows, 11) == ['no', 'yes', 'yes'] and 'at most 3.00 m' in rows[0]['value']


def test_corrected_position_without_records(made):
    made.events['robot3'] = None
    assert answers(records.tried(11, corrected.judge, made.run(), OPT), 11) == ['not shown']


def test_health(made):
    run = made.run()
    assert answers(health.dead(run, OPT) + health.falls(run, OPT), 7) == ['yes'] * 4
    made.add('launch.log', '\x1b[31m[robot2/skid_merge-104] process has died [pid 1, exit code -11]\x1b[0m\n')
    made.gt[900]['gt']['robot1'][3] = -46.
    rows = health.dead(made.run(), OPT) + health.falls(made.run(), OPT)
    assert answers(rows, 7) == ['no', 'no', 'yes', 'yes'] and 'skid_merge' in rows[0]['note']


def test_a_tilt_at_the_drop_is_left_out_only_when_asked(made):
    made.gt[2]['gt']['robot1'][4] = 60.
    assert answers(health.falls(made.run(), OPT, 5.), 7) == ['yes'] * 3
    assert answers(health.falls(made.run(), OPT), 7) == ['no', 'yes', 'yes']


def test_health_without_the_log(made):
    made.drop('launch.log')
    assert answers(records.tried(7, health.dead, made.run(), OPT), 7) == ['not shown']


@pytest.mark.parametrize('seconds,answer', [(15., 'yes'), (30., 'no')])
def test_standing_with_a_region(made, seconds, answer):
    made.stop('robot2', 400., 400. + seconds)
    rows = standing.judge(made.run(), OPT)
    assert answers(rows, 12) == ['yes', answer, 'yes'] and answers(rows, 13) == ['by hand'] * 3


def test_standing_without_a_region_is_only_reported(made):
    made.stop('robot2', 400., 460.)
    for e in made.cbba['robot2']:
        if e['event'] == 'state' and 380 < e['stamp_s'] < 480:
            e['data']['key'] = ''
    rows = standing.judge(made.run(), OPT)
    assert answers(rows, 12) == ['yes'] * 3 and 'without a refusal 61 s' in rows[3]['note']


def test_the_drones_refused_goals_count(made):
    made.stop('robot3', 400., 460.)
    for e in made.cbba['robot3']:
        if e['event'] == 'state':
            e['data']['key'] = ''
    made.planner['robot3'] = [dict(event='backend_goal_rejected', sim_s=float(t)) for t in range(400, 460, 5)]
    assert answers(standing.judge(made.run(), OPT), 12) == ['yes', 'yes', 'no']


def test_written_waits_do_not_count(made):
    made.stop('robot1', 400., 460.)
    for e in made.radio['robot1']:
        if e['event'] == 'state' and 380 < e['sim_s'] < 480:
            e['wait_phase'] = 'group'
    assert answers(standing.judge(made.run(), OPT), 12) == ['yes'] * 3


def test_a_real_turn_does_not_count_until_a_full_round():
    t = [.5 * i for i in range(121)]
    still = [(0., 0.)] * len(t)
    turn = [20. * x for x in t]                 # 20 deg/s: the first 360 deg end at 18 s
    assert len(standing.seconds(t, still, 0, 60)) == 61
    left = standing.seconds(t, still, 0, 60, turn)
    assert min(left) == 19 and max(left) == 60


def test_who_stands_at_the_end_is_said(made):
    made.stop('robot2', 900., 1010.)
    rows = [x for x in standing.judge(made.run(), OPT) if x['line'] == 13]
    assert 'moves at the end' in rows[0]['value'] and 'STANDS at the end, since 900 s: with a region' in rows[1]['value']


def test_sent_home_is_a_no(made):
    made.add('launch.log', '[ WARN]: HOMING ENGAGED\n')
    assert 'no' in answers(standing.judge(made.run(), OPT), 13)


def test_standing_without_records(made):
    made.planner['robot1'] = None
    assert [x['answer'] for x in records.tried((12, 13), standing.judge, made.run(), OPT)] == ['not shown'] * 2


def test_without_the_log_only_line_13_is_open(made):
    made.drop('launch.log')
    rows = standing.judge(made.run(), OPT)
    assert answers(rows, 12) == ['yes'] * 3 and 'not shown' in answers(rows, 13)


def test_a_cut_last_line_is_left_out(made):
    made.run()
    made.add('gt_lio_diag.jsonl', '{"t": 1010.5, "gt": {"rob')
    assert records.Run(made.path).end == 1010.


def test_poses():
    T = records.pose6([1, 2, 3, 0, 0, 90])
    assert abs(T[1, 0] - 1) < 1e-9 and T[2, 3] == 3
    assert abs(records.pose6_rad([0, 0, 0, 0, 0, math.pi / 2])[1, 0] - 1) < 1e-9


def test_a_folder_that_is_no_run(tmp_path):
    with pytest.raises(records.Missing):
        records.Run(str(tmp_path))
