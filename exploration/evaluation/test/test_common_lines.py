"""The programs of common/ on made-up records: one run that passes, one that fails its line, one with the record missing."""
import math
import os

import pytest
from made_run import Made, answers, line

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
    rows = team.judge(made.run(), OPT, ANCHOR)
    assert [line(rows, n) for n in (2, 5, 6)] == ['yes', 'yes', 'not shown'] and 'robot2_rssi_inlet.jsonl' in rows[2]['note']      # 2 and 5 are shown by the auction logs
    for name in ('coop_cbba_robot2.jsonl', 'robot2_rssi_inlet.jsonl'):
        made.write(name, '')
    made.cbba['robot2'] = made.radio['robot2'] = None
    rows = team.judge(made.run(), OPT, ANCHOR)
    assert [line(rows, n) for n in (2, 5, 6)] == ['yes', 'not shown', 'not shown']      # everybody was at the anchor, by the truth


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
    assert answers(team.inside(run, [[-50, -50], [100, -50], [100, 50], [-50, 50]], OPT), 14) == ['yes'] * 3
    assert answers(team.inside(run, [[-50, -50], [20, -50], [20, 50], [-50, 50]], OPT), 14) == ['yes', 'yes', 'no']


def test_registrations(made):
    assert answers(registrations.judge(made.run(), OPT), 3) == ['yes']


@pytest.mark.parametrize('shift,answer', [(1.9, 'yes'), (2.0, 'no'), (2.1, 'no')])
def test_a_wrong_registration(made, shift, answer):
    made.events['robot2'][0]['T'] = [list(x) for x in made.events['robot2'][0]['T']]
    made.events['robot2'][0]['T'][0][3] += shift
    run = made.run()
    error = max(x['error'] for r in run.robots for x in registrations.crosses(run, r))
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
    assert answers(corrected.judge(made.run(), OPT), 11) == ['yes', 'yes', 'not shown']


def test_health(made):
    run = made.run()
    assert answers(health.dead(run, OPT) + health.falls(run, OPT), 7) == ['yes'] * 4
    made.add('launch.log', '\x1b[31m[robot2/skid_merge-104] process has died [pid 1, exit code -11]\x1b[0m\n')
    made.gt[900]['gt']['robot1'][3] = -46.
    rows = health.dead(made.run(), OPT) + health.falls(made.run(), OPT)
    assert answers(rows, 7) == ['no', 'no', 'yes', 'yes'] and 'skid_merge' in rows[0]['note']


def test_a_required_program_that_died_is_a_no(made):
    # as roslaunch writes it: the name on one line, 'process has died' without a name on the next
    made.add('launch.log', '\x1b[31m' + '=' * 80 + 'REQUIRED process [robot2/lio_core/bievr_odom_relay-42] has died!\n'
                           'process has died [pid 1089, exit code 1, cmd /a/program __name:=bievr_odom_relay]\nInitiating shutdown!\n')
    rows = health.dead(made.run(), OPT)
    assert answers(rows, 7) == ['no'] and rows[0]['note'] == 'robot2/lio_core/bievr_odom_relay-42'


LOG = 'ros_logs/7ec917f0/roslaunch-host-638.log'
REQUIRED = '[roslaunch][ERROR] 2026-12-30 22:49:54,294: ' + '=' * 80 + 'REQUIRED process [robot2/planner-54] has died!\nprocess has died [pid 1089, exit code 1]\n'
ORDINARY = '[roslaunch][ERROR] 2026-12-30 22:49:54,294: [robot2/planner-54] process has died [pid 1089, exit code 1]\n'
END = ('[roslaunch.pmon][INFO] 2026-12-30 22:49:54,390: ProcessMonitor.shutdown <ProcessMonitor(ProcessMonitor-1, started daemon 1)>\n'
       '[roslaunch][INFO] 2026-12-30 22:49:54,398: [robot3/scene_fence-107] killing on exit\n')


@pytest.mark.parametrize('death', [REQUIRED, ORDINARY])
def test_a_death_before_the_stop_is_a_no_and_one_while_closing_is_only_named(made, death):
    os.makedirs(os.path.dirname(made.run().path_to(LOG)))
    # launch.log has the report behind the end in both cases: roslaunch writes it there through a buffer
    made.add('launch.log', '[robot3/scene_fence-107] killing on exit\n' + death)
    made.write(LOG, death + END)
    rows = health.dead(made.run(), OPT)
    assert answers(rows, 7) == ['no'] and rows[0]['note'] == 'robot2/planner-54'
    made.write(LOG, END + death)
    rows = health.dead(made.run(), OPT)
    assert answers(rows, 7) == ['yes'] and rows[0]['note'] == 'died while closing: robot2/planner-54'


@pytest.mark.parametrize('death', ["[ERROR] [planner-46]: process has died [pid 93, exit code -6, cmd '/a/planner']\n", '[INFO] [launch.user]: REQUIRED process [planner-46] has died!\n'])
def test_ros2_the_order_of_launch_log_decides(made, death):
    whole = made.run().text('launch.log')
    stop = '[planner-46] [INFO] [1797374148.897494372] [rclcpp]: signal_handler(SIGINT/SIGTERM)\n'
    made.write('launch.log', whole + death + stop)
    assert answers(health.dead(made.run(), OPT), 7) == ['no']
    made.write('launch.log', whole + stop + death)
    rows = health.dead(made.run(), OPT)
    assert answers(rows, 7) == ['yes'] and rows[0]['note'] == 'died while closing: planner-46'


def test_ros1_without_roslaunch_s_own_log_a_death_counts_as_before_the_stop(made):
    made.add('launch.log', '[robot3/scene_fence-107] killing on exit\n' + ORDINARY)
    assert answers(health.dead(made.run(), OPT), 7) == ['no']


def test_a_cut_log_is_no_yes_but_a_death_in_it_is_a_no(made):
    made.write('launch.log', '[ INFO] [1800000050.000, 10.000]: a line\n')
    assert answers(records.tried(7, health.dead, made.run(), OPT), 7) == ['not shown']
    made.add('launch.log', '[robot2/skid_merge-104] process has died [pid 1, exit code -11]\n')
    assert answers(health.dead(made.run(), OPT), 7) == ['no']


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
    rows = standing.judge(made.run(), OPT)
    assert answers(rows, 12) == ['not shown', 'yes', 'yes']
    made.stop('robot1', 400., 460.)                 # 60 s with a region are a no without the planner's log too
    assert answers(standing.judge(made.run(), OPT), 12) == ['no', 'yes', 'yes']


def test_without_the_log_only_line_13_is_open(made):
    made.drop('launch.log')
    rows = standing.judge(made.run(), OPT)
    assert answers(rows, 12) == ['yes'] * 3 and 'not shown' in answers(rows, 13)


def early_end(made, r, t=900.):
    for d in made.gt:
        if d['t'] > t:
            del d['gt'][r]


@pytest.mark.parametrize('fault', [False, True])
def test_a_fault_in_the_record_is_a_no_though_the_truth_ends_early(made, fault):
    """a fall, 3 m off, outside the border and 60 s standing at 300 s; the truth of the robot ends at 900 of 1010 s"""
    if fault:
        made.stop('robot2', 300., 360.)
        for d in made.gt:
            if d['t'] == 250.:
                d['gt']['robot2'] = d['gt']['robot2'][:3] + [80., 0., 0.]
            if d['t'] == 280.:
                d['gt']['robot2'] = [d['gt']['robot2'][0], -80.] + d['gt']['robot2'][2:]
    early_end(made, 'robot2')
    run, want = made.run(), 'no' if fault else 'not shown'
    border = [[-50, -50], [100, -50], [100, 50], [-50, 50]]
    for n, rows in ((7, health.falls(run, OPT)), (11, corrected.judge(run, OPT)), (12, standing.judge(run, OPT)), (14, team.inside(run, border, OPT))):
        assert answers(rows, n) == ['yes', want, 'yes'], (n, rows)


def test_a_fault_of_one_robot_is_not_hidden_by_another_without_records(made):
    made.radio['robot1'].append(dict(event='wait_release', sim_s=150., cause='timeout'))
    made.cbba['robot1'].insert(0, dict(event='round', stamp_s=100., data=dict(round=1, reason='x')))
    made.events['robot1'][0]['T'] = [list(x) for x in made.events['robot1'][0]['T']]
    made.events['robot1'][0]['T'][0][3] += 5.
    for what in (made.cbba, made.radio, made.events, made.fusion, made.planner):
        what['robot3'] = None
    run = made.run()
    rows = team.judge(run, OPT, ANCHOR) + registrations.judge(run, OPT)
    assert [line(rows, n) for n in (3, 5, 6)] == ['no', 'no', 'no']


def test_a_log_that_ends_early_says_nothing_about_what_is_not_in_it(made):
    for r in made.cbba:
        made.cbba[r] = [e for e in made.cbba[r] if e['event'] == 'state' and e['stamp_s'] < 260]
        made.radio[r] = [e for e in made.radio[r] if e['event'] == 'state']
    assert answers(team.judge(made.run(), OPT, ANCHOR), 5) == ['not shown']


def test_a_radio_log_that_ends_before_the_team_was_whole_is_no_yes(made):
    made.radio['robot2'] = [dict(event='state', sim_s=20.)]
    rows = team.judge(made.run(), OPT, ANCHOR)
    assert line(rows, 6) == 'not shown' and 'robot2_rssi_inlet.jsonl after 20 s' in rows[2]['note']
    made.radio['robot2'].append(dict(event='wait_release', sim_s=21., cause='timeout'))
    assert line(team.judge(made.run(), OPT, ANCHOR), 6) == 'no'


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
