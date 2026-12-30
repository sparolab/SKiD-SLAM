"""The Gazebo part and judge_run.py on made-up records."""
import os

import numpy as np
import pytest
from made_run import UNIT, Made, answers, line

import contacts
import judge
import judge_run
import mesh
import records
import robots

OPT = dict(length_s=1000)
DAE = """<?xml version="1.0"?><COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema"><asset><unit meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_geometries><geometry id="g"><mesh><source id="p"><float_array id="a" count="%d">%s</float_array></source>
<vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
<%s count="%d"><input semantic="VERTEX" source="#v" offset="0"/><input semantic="NORMAL" source="#n" offset="1"/><p>%s</p></%s></mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="s"><node id="n"><matrix>1 0 0 %g 0 1 0 0 0 0 1 0 0 0 0 1</matrix><instance_geometry url="#g"/></node></visual_scene></library_visual_scenes></COLLADA>"""


def wall(path, x, kind='triangles', shift=0.):
    """a mesh file with one upright wall at x, y -40 to 40, z -5 to 5 (the scene puts the campus 1 m higher)"""
    p = [(x - shift, y, z) for y, z in ((-40, -5), (40, -5), (40, 5), (-40, 5))]
    index = ' '.join('%d 0' % i for i in (0, 1, 2, 0, 2, 3))
    with open(str(path), 'w') as f:
        f.write(DAE % (12, ' '.join('%g' % v for q in p for v in q), kind, 2, index, kind, shift))
    return str(path)


@pytest.fixture
def made(tmp_path):
    (tmp_path / 'run').mkdir()
    return Made(tmp_path / 'run')


def test_the_mesh_reader(tmp_path):
    T = mesh.triangles(wall(tmp_path / 'w.dae', 7., shift=2.), 'campus')
    assert T.shape == (2, 3, 3) and np.allclose(T[:, :, 0], 7.) and T[:, :, 2].max() == 6. and T[:, :, 2].min() == -4.


@pytest.mark.parametrize('kind', ['polylist', 'polygons'])
def test_a_mesh_that_would_be_read_in_part_is_refused(tmp_path, made, kind):
    rows = records.tried(10, contacts.judge, made.run(), dict(OPT, mesh=wall(tmp_path / 'w.dae', 50., kind)))
    assert answers(rows, 10) == ['not shown'] and kind in rows[0]['note']


# the drone, a cylinder of 0.40 m, comes as far as x = 28 m
@pytest.mark.parametrize('x,answer,near', [(29., 'yes', False), (28.41, 'yes', True), (28.39, 'yes', True), (28.3, 'no', True)])
def test_contact(tmp_path, made, x, answer, near):
    rows = contacts.judge(made.run(), dict(OPT, mesh=wall(tmp_path / 'w.dae', x)))
    assert answers(rows, 10) == ['yes', 'yes', answer] and ('near, not decidable' in rows[2]['note']) == near


# robot2 comes as far as x = 16 m and back to 6 m, facing +x. ANYmal D: its body reaches 0.447 m ahead, the walking legs 0.543 m ahead and 0.576 m behind;
# the box of the ANYmal C, used for both before: 0.625 m
@pytest.mark.parametrize('x,which,answer,legs,old', [(16.60, 'anymal_d', 'yes', 0, 1), (16.50, 'anymal_d', 'by hand', 1, 1), (16.40, 'anymal_d', 'no', 1, 1), (5.45, 'anymal_d', 'by hand', 1, 1),
                                                     (16.70, 'anymal_d', 'yes', 0, 0), (16.60, 'anymal_c', 'no', None, None), (16.60, None, 'no', None, None)])
def test_the_anymal_d_has_its_own_outline(tmp_path, x, which, answer, legs, old):
    run = Made(tmp_path, end=70.).run()       # one round
    if which:
        run.env['SKID_R2_ROBOT'] = which
    r = contacts.judge(run, dict(length_s=60, mesh=wall(tmp_path / 'w.dae', x)))[1]
    assert r['answer'] == answer
    assert ('not decidable: ' in r['value']) == ('decides nothing' in r['note']) == (which == 'anymal_d')
    if which == 'anymal_d':
        assert (int(r['value'].rsplit(' ', 1)[1]) > 0) == ('in the box of the walking legs' in r['note']) == bool(legs)
        assert ('decides nothing): 0 contacts' not in r['note']) == bool(old)


def test_a_run_too_short_is_not_shown_though_the_legs_box_was_touched(tmp_path):
    run = Made(tmp_path, end=70.).run()
    run.env['SKID_R2_ROBOT'] = 'anymal_d'
    r = contacts.judge(run, dict(length_s=1000, mesh=wall(tmp_path / 'w.dae', 16.50)))[1]
    assert r['answer'] == 'not shown' and 'in the box of the walking legs' in r['note']


def test_contact_without_a_mesh(made):
    rows = records.tried(10, contacts.judge, made.run(), dict(OPT, mesh='/nowhere/campus.dae'))
    assert answers(rows, 10) == ['not shown'] and '/nowhere' in rows[0]['note']


def test_a_wall_nobody_comes_near(tmp_path, made):
    assert answers(contacts.judge(made.run(), dict(OPT, mesh=wall(tmp_path / 'w.dae', 500.))), 10) == ['yes'] * 3


def test_keyframe_links(made):
    assert answers(judge.keyframe_links(made.run(), OPT), 1) == ['yes']
    text = open(made.path + '/link_log.csv').read()
    made.write('link_log.csv', text.replace('robot3,robot1,keyframe,100,1', 'robot3,robot1,keyframe,100,0'))
    assert answers(judge.keyframe_links(made.run(), OPT), 1) == ['no']
    made.drop('link_log.csv')
    assert answers(records.tried(1, judge.keyframe_links, made.run(), OPT), 1) == ['not shown']


def test_frames(made):
    assert set(answers(judge.first_frame(made.run(), OPT), 4)) == {'yes'} and set(answers(judge.frame_to_the_end(made.run(), OPT), 9)) == {'yes'}


def test_a_wrong_first_and_a_wrong_last_frame(made):
    made.fusion['robot1'][1]['frames']['robot2'] = made.frame('robot1', 'robot2')[:]
    made.fusion['robot1'][1]['frames']['robot2'][1] += 2.1
    assert answers(judge.first_frame(made.run(), OPT), 4).count('no') == 1 and answers(judge.frame_to_the_end(made.run(), OPT), 9).count('no') == 1
    made.fusion['robot1'][1]['frames']['robot2'][1] -= 2.1
    made.fusion['robot3'][2]['frames']['robot2'][1] += 2.1
    assert 'no' not in answers(judge.first_frame(made.run(), OPT), 4) and answers(judge.frame_to_the_end(made.run(), OPT), 9).count('no') == 1


def test_a_wrong_frame_in_between_is_said_and_does_not_decide(made):
    bad = dict(made.fusion['robot1'][1], replay_time=500., frames={q: [v + 3. * (k == 0) for k, v in enumerate(f)] for q, f in made.fusion['robot1'][1]['frames'].items()})
    made.fusion['robot1'].insert(2, bad)
    rows = judge.frame_to_the_end(made.run(), OPT)
    assert set(answers(rows, 9)) == {'yes'} and 'THE TWO LOOKS DISAGREE: under 2 m here' in rows[-1]['note'] and '3.0' in rows[-1]['note']


def test_the_frame_at_the_first_auction_is_said_and_does_not_decide(made):
    assert 'DISAGREE' not in judge.first_frame(made.run(), OPT)[-1]['note']
    frames = {q: [v + 3. * (k == 0) for k, v in enumerate(f)] for q, f in made.fusion['robot1'][1]['frames'].items()}
    made.fusion['robot1'].insert(2, dict(event='frames', replay_time=245., frames=frames))
    rows = judge.first_frame(made.run(), OPT)
    assert set(answers(rows, 4)) == {'yes'} and 'DISAGREE: under 2 m here' in rows[-1]['note']
    made.fusion['robot1'][1]['frames'], made.fusion['robot1'][2]['frames'] = made.fusion['robot1'][2]['frames'], made.fusion['robot1'][1]['frames']
    rows = judge.first_frame(made.run(), OPT)
    assert answers(rows, 4).count('no') == 2 and 'DISAGREE: 2 m or more here' in rows[-1]['note']


def test_frames_without_records(made):
    made.fusion['robot2'] = None
    assert line(judge.frame_to_the_end(made.run(), OPT), 9) == 'not shown'
    made.fusion['robot1'][2]['frames']['robot3'][1] += 2.1       # a wrong frame of another robot stays a no
    assert line(judge.frame_to_the_end(made.run(), OPT), 9) == 'no'


def test_wrong_frames_are_a_no_without_the_auction_log(made):
    made.fusion['robot1'][1]['frames']['robot2'][1] += 2.1
    made.cbba['robot3'] = None
    rows = judge.frame_to_the_end(made.run(), OPT)
    assert line(rows, 9) == line(judge.first_frame(made.run(), OPT), 4) == 'no' and 'not possible, missing: coop_cbba_robot3.jsonl' in rows[-1]['note']


@pytest.mark.parametrize('x,want', [(28.3, 'no'), (500., 'not shown')])
def test_a_contact_is_a_no_though_the_truth_ends_early(tmp_path, made, x, want):
    for d in made.gt:
        if d['t'] > 900:
            del d['gt']['robot3']
    assert answers(contacts.judge(made.run(), dict(OPT, mesh=wall(tmp_path / 'w.dae', x))), 10) == ['yes', 'yes', want]


def test_one_robot_is_no_team(tmp_path, capsys):
    made = Made(tmp_path)
    made.run()
    text = open(made.path + '/scene_profile_env.txt').read()
    made.write('scene_profile_env.txt', text.replace('COUNT=3', 'COUNT=1'))
    assert judge_run.main([made.path]) == 2 and 'this run has 1 robot' in capsys.readouterr().out
    run = records.Run(made.path)
    assert answers(judge.first_frame(run, OPT), 4) == ['not shown']      # no pair, and no error either


def test_speed(made):
    rows = judge.speed(made.run(), OPT)
    assert rows[0]['answer'] == 'not measured' and rows[0]['value'] == 'real-time factor 0.200, from 10 to 1010 s'


def test_border(made, tmp_path):
    assert answers(judge.border(made.run(), OPT), 14) == ['yes'] * 3
    small = tmp_path / 'f.yaml'
    small.write_text('keep_in: [[-50, -50], [20, -50], [20, 50], [-50, 50]]\n')
    assert answers(judge.border(made.run(), dict(OPT, fence=str(small))), 14) == ['yes', 'yes', 'no']


def test_the_mine_has_no_border(tmp_path):
    assert answers(judge.border(Made(tmp_path, scene='mine').run(), OPT), 14) == ['']


@pytest.mark.parametrize('x,y,yaw,want', [(2., 0., 0., 2 - .4625 - .465), (.9, 0., 0., .9 - .4625 - .465), (0., 1., 0., 1 - .35 - .265), (2., 0., 90., 2 - .4625 - .265),
                                         (2., 2., 0., np.hypot(2 - .4625 - .465, 2 - .35 - .265)), (1., 0., 45., 1 - .4625 - (.465 + .265) / 2 ** .5),
                                         (0., 0., 90., -.4625 - .265), (0., 0., 0., -.35 - .265), (.2, 0., 90., .2 - .4625 - .265)])     # across each other, on each other
def test_the_gap_of_two_outlines(x, y, yaw, want):
    A, B = robots.corners(0, 0, 0, (.4625, .35)), robots.corners(x, y, np.radians(yaw), (.465, .265))
    assert abs(robots.apart(A, B) - want) < 1e-9 and abs(robots.apart(B, A) - want) < 1e-9


def test_robots_that_meet_are_named_and_nothing_is_judged(made, capsys):
    rows = robots.together(made.run(), OPT)
    assert [r['answer'] for r in rows] == [''] * 3 and all('never within 6 m' in r['value'] for r in rows)
    for d in made.gt:                                      # the ANYmal walks behind the Scout, for 10 s with 5 cm of overlap; the drone 1 m above the Scout
        a = d['gt']['robot1']
        d['gt']['robot2'] = [a[0] - (.4625 + .465 + (-.05 if 500 <= d['t'] < 510 else .4)), a[1], a[2] + .3, 0., 0., 0.]
        d['gt']['robot3'] = [a[0], a[1], a[2] + .32 + .27 + 1., 0., 0., 0.]
    value = {r['value'].split(':')[0]: r['value'] for r in robots.together(made.run(), OPT)}
    assert 'smallest gap -0.05 m at 500 s, outlines overlap for 9.' in value['Scout-ANYmal'] or 'overlap for 10.' in value['Scout-ANYmal']
    assert 'smallest gap 1.00 m' in value['Scout-drone'] and 'overlap' not in value['Scout-drone']
    assert 'robots\n      Scout-ANYmal' in whole_run(made, capsys, '--mesh', '/nowhere/campus.dae')[1]


def whole_run(made, capsys, *more):
    code = judge_run.main([made.path] + list(more))
    return code, capsys.readouterr().out


def test_a_whole_run_that_passes(tmp_path, made, capsys):
    made.run()
    code, out = whole_run(made, capsys, '--mesh', wall(tmp_path / 'w.dae', 500.))
    assert code == 0 and out.strip().split('\n')[-1] == 'no line failed; by hand: 13; not measured: 8'


def test_without_the_mesh_it_is_not_shown(made, capsys):
    made.run()
    code, out = whole_run(made, capsys, '--mesh', '/nowhere/campus.dae')
    assert code == 2 and 'not shown: 10' in out.strip().split('\n')[-1]


def test_a_failed_line_counts_more_than_a_missing_record(made, capsys):
    made.gt[900]['gt']['robot1'][3] = 80.
    made.run()
    code, out = whole_run(made, capsys, '--mesh', '/nowhere/campus.dae')
    assert code == 1 and out.strip().split('\n')[-1].startswith('LINES FAILED: 7')


def test_a_short_run_never_passes(tmp_path, capsys):
    (tmp_path / 'run').mkdir()
    made = Made(tmp_path / 'run', end=400.)
    made.fusion = {r: v[:2] for r, v in made.fusion.items()}
    made.run()
    code, out = whole_run(made, capsys, '--mesh', wall(tmp_path / 'w.dae', 500.))
    assert code == 2 and 'LINES FAILED' not in out


def start_of(tmp_path, end=107.):
    """a short start: nobody has met anybody, no auction, no frame"""
    (tmp_path / 'run').mkdir()
    made = Made(tmp_path / 'run', end=end)
    for d in made.gt:                 # everybody far from the anchor
        for k, r in enumerate(made.gt[0]['gt']):
            d['gt'][r] = [d['gt'][r][0], d['gt'][r][1] + 40. + 20. * k] + d['gt'][r][2:]
    for k, r in enumerate(made.gt[0]['gt']):
        made.start[r][1] += 40. + 20. * k
    for r in made.cbba:
        made.cbba[r] = [dict(event='state', stamp_s=float(t), data=dict(key='')) for t in range(8, int(end))]
        made.radio[r] = [e for e in made.radio[r] if e['event'] == 'state' and e['sim_s'] < end]
        made.events[r] = [dict(event='worker_ready', replay_time=1.)]
        made.fusion[r] = []            # written as an empty file
    return made


def table(made, tmp_path, *more):
    made.run()
    out = []
    code = judge_run.report(judge.judge(records.Run(made.path), dict(dict(length_s=1000, mesh=wall(tmp_path / 'w.dae', 500.)), **dict(more))), out=out.append)
    return code, {int(x[:2]): x[4:16].strip() for x in out if x[:2].strip().isdigit()}, '\n'.join(out)


def test_a_start_with_nothing_in_it_says_neither_yes_nor_no(tmp_path):
    made = start_of(tmp_path)
    made.write('link_log.csv', 't,src,dst,name,bytes,delivered\n')
    made.write('link_state.csv', 't,src,dst,up,rssi_dbm\n')
    code, said, out = table(made, tmp_path)
    assert code == 2 and [said.pop(8), said.pop(13)] == ['not measured', 'by hand'] and set(said.values()) == {'not shown'} and len(said) == 12, out


def test_the_same_run_counted_as_whole_fails_only_where_something_had_to_happen(tmp_path):
    made = start_of(tmp_path)
    made.write('link_log.csv', 't,src,dst,name,bytes,delivered\n' + ''.join('%d,robot1,robot2,meet_state,39,0\n' % t for t in (1, 50, 106)))      # sent, never delivered
    code, said, out = table(made, tmp_path, ('length_s', 100))
    assert code == 1 and [n for n in said if said[n] == 'NO'] == [1, 2, 5], out
    assert [n for n in said if said[n] == 'yes'] == [6, 7, 10, 11, 14] and [said[n] for n in (3, 4, 9, 12)] == ['not shown'] * 4, out


def test_a_short_start_with_registrations_and_no_frame(tmp_path):
    made = start_of(tmp_path)
    for r in made.fusion:
        mate = next(q for q in made.fusion if q != r)
        made.events[r].append(dict(event='cross', cross_id=0, target_robot_id=r, source_robot_id=mate, replay_time=60., X_target=UNIT, X_source=UNIT, T=made.frame(r, mate, 4)))
        made.fusion[r] = [dict(event='pcm', cross_id=0, replay_time=60.)]
    code, said, out = table(made, tmp_path)
    assert code == 2 and said[1] == 'yes' and said[3] == said[4] == said[9] == 'not shown' and 'no frame yet' in out and 'DISAGREE' not in out, out
    code, said, out = table(made, tmp_path, ('length_s', 100))
    assert code == 1 and said[4] == said[9] == 'NO' and 'no frame was ever published' in out and 'DISAGREE' not in out, out


def test_a_short_start_with_empty_files(tmp_path):
    code, said, out = table(start_of(tmp_path), tmp_path)
    assert code == 2 and 'empty: skid_merge/fusion_robot1.jsonl' in out and 'missing: skid_merge' not in out, out


def test_a_wrong_frame_is_a_no_in_a_short_run_too(tmp_path):
    (tmp_path / 'run').mkdir()
    made = Made(tmp_path / 'run', end=400.)
    made.fusion = {r: v[:2] for r, v in made.fusion.items()}
    made.fusion['robot1'][1]['frames']['robot2'][1] += 2.1
    code, said, out = table(made, tmp_path)
    assert code == 1 and said[4] == said[9] == 'NO', out


def test_no_robot_left_early_though_the_team_was_never_whole(tmp_path):
    _, said, out = table(start_of(tmp_path, end=1010.), tmp_path)
    assert said[6] == 'yes' and 'the team was never whole, and no robot left' in out and said[2] == said[5] == 'NO', out


def test_without_records_only_what_the_truth_shows_is_a_yes(tmp_path):
    (tmp_path / 'run').mkdir()
    made = Made(tmp_path / 'run')
    made.run()
    for folder, _, files in os.walk(made.path):
        for f in files:
            if f not in ('scene_profile_env.txt', 'runtime_env.txt', 'exit_reason.txt', 'gt_lio_diag.jsonl'):
                open(os.path.join(folder, f), 'w').close()
    out = []
    code = judge_run.report(judge.judge(records.Run(made.path), dict(length_s=1000, mesh=wall(tmp_path / 'w.dae', 500.))), out=out.append)
    said = {int(x[:2]): x[4:16].strip() for x in out if x[:2].strip().isdigit()}
    assert code == 2 and [n for n in said if said[n] == 'yes'] == [10, 14] and 'NO' not in said.values()


def test_a_robot_whose_truth_ends_early_gets_no_yes(tmp_path):
    (tmp_path / 'run').mkdir()
    made = Made(tmp_path / 'run')
    for d in made.gt:
        if d['t'] > 500:
            del d['gt']['robot2']
    code, said, out = table(made, tmp_path)
    assert code == 2 and said[10] == said[14] == said[12] == 'not shown' and 'its ground truth ends at 500 s' in out, out


def test_a_run_that_has_not_ended(made, capsys):
    made.run()
    made.drop('exit_reason.txt')
    code, out = whole_run(made, capsys)
    assert code == 2 and 'nothing is judged' in out and 'yes' not in out


def test_nothing_to_judge(tmp_path, capsys):
    (tmp_path / 'exit_reason.txt').write_text('reason=x\n')
    assert judge_run.main([str(tmp_path)]) == 2 and 'nothing can be judged' in capsys.readouterr().out
