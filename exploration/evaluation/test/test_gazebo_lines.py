"""The Gazebo part and judge_run.py on made-up records."""
import numpy as np
import pytest
from made_run import Made, answers

import contacts
import judge
import judge_run
import mesh
import records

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
    assert answers(records.tried(9, judge.frame_to_the_end, made.run(), OPT), 9) == ['not shown']


def test_speed(made):
    rows = judge.speed(made.run(), OPT)
    assert rows[0]['answer'] == 'not measured' and rows[0]['value'] == 'real-time factor 0.200'


def test_border(made, tmp_path):
    assert answers(judge.border(made.run(), OPT), 14) == ['yes'] * 3
    small = tmp_path / 'f.yaml'
    small.write_text('keep_in: [[-50, -50], [20, -50], [20, 50], [-50, 50]]\n')
    assert answers(judge.border(made.run(), dict(OPT, fence=str(small))), 14) == ['yes', 'yes', 'no']


def test_the_mine_has_no_border(tmp_path):
    assert answers(judge.border(Made(tmp_path, scene='mine').run(), OPT), 14) == ['']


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


def test_a_run_that_has_not_ended(made, capsys):
    made.run()
    made.drop('exit_reason.txt')
    code, out = whole_run(made, capsys)
    assert code == 2 and 'nothing is judged' in out and 'yes' not in out


def test_nothing_to_judge(tmp_path, capsys):
    (tmp_path / 'exit_reason.txt').write_text('reason=x\n')
    assert judge_run.main([str(tmp_path)]) == 2 and 'nothing can be judged' in capsys.readouterr().out
