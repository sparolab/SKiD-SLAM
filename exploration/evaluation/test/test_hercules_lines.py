"""The programs of hercules/, common/links.py and common/frames.py on made-up records: a run that passes, one that fails its line, one with the record missing."""
import importlib.util
import json
import os
import sys

import numpy as np
import pytest
from made_run import HERE, ROBOTS, Made, answers, line, place

sys.path.append(os.path.join(HERE, '..', 'hercules'))
import border
import contact
import frames
import links
import records
import relative_error
import simulator

OPT = dict(length_s=1000)
PLATFORM = dict(robot1='hercules_husky', robot2='hercules_go2', robot3='drone')
LIDAR = dict(robot1=.45, robot2=.15, robot3=.15)
FAR = dict(name='house', kind='building', center=[200., 0., 5.], size=[10., 10., 10.], yaw_deg=0.)


class Hercules(Made):
    """the same three tracks in this simulator, with truth.bin at 10 Hz, the robots' own poses and a map"""

    def __init__(self, folder, end=1010., scene='town'):
        super().__init__(folder, end)
        self.start = {r: np.add(place(r, 1.)[:3], [0, 0, LIDAR[r]]).tolist() for r in ROBOTS}
        for r in ROBOTS:
            for e in self.events[r] + self.fusion[r]:
                if e['event'] == 'cross':
                    e['T'] = self.frame(e['target_robot_id'], e['source_robot_id'], 4)
                if e['event'] == 'frames':
                    e['frames'] = {q: self.frame(r, q) for q in e['frames']}
        self.write('scene_profile_env.txt', 'SKID_SCENE=hercules_%s\nSKID_ROBOT_COUNT=3\n' % scene + ''.join('SKID_R%s_PLATFORM=%s\n' % (r[5:], p) for r, p in PLATFORM.items()))
        self.write('runtime_env.txt', 'SIMULATOR=HERCULES\n')
        self.write('truth_subscribers.jsonl', ''.join(json.dumps(dict(wall_s=10. * k, ok=True, readers=[['/truth', '/bridge', 'scoring log']])) + '\n' for k in range(int(end / 10))))
        self.delay(.01)
        self.boxes = [FAR]
        self.t = np.round(np.arange(1, end + .05, .1), 1)
        self.truth = np.zeros((len(self.t), 40))
        self.truth[:, 0] = np.round(self.t * 1e9)
        for k, r in enumerate(ROBOTS):
            self.truth[:, 1 + 13 * k:4 + 13 * k] = [place(r, t)[:3] for t in self.t]
            self.truth[:, 7 + 13 * k] = 1.

    def delay(self, seconds):
        self.add('launch.log', ''.join('largest delay behind the simulator %.3f s\n' % x for x in [9.] + [.01] * int(self.end / 10) + [seconds]))

    def nothing_yet(self):
        """no link up, no team, no auction; the switches are on and the robots announce their maps"""
        self.write('link_state.csv', 't,src,dst,up,rssi_dbm\n' + ''.join('5,%s,%s,0,-99\n' % (a, b) for a in ROBOTS for b in ROBOTS if a != b))
        self.write('link_log.csv', 't,src,dst,name,bytes,delivered\n' + ''.join('50,%s,%s,keyframe,100,0\n' % (a, b) for a in ROBOTS for b in ROBOTS if a != b))
        for r in ROBOTS:
            self.cbba[r] = [dict(event='state', stamp_s=float(t), data={}) for t in range(8, int(self.end))]
            self.radio[r] = [e for e in self.radio[r] if e['event'] == 'state']
            self.events[r], self.fusion[r] = [dict(event='keyframe', replay_time=10.)], []

    def run(self):
        self.truth.tofile(os.path.join(self.path, 'truth.bin'))
        for k, r in enumerate(ROBOTS):
            own = self.truth[:, 1 + 13 * k:4 + 13 * k] - place(r, 1.)[:3]
            self.write('state_%s.csv' % r, 'h\n' + ''.join('%d,%.6f,%.6f,%.6f,0,0,0,1\n' % (n, *p) for n, p in zip(self.truth[:, 0], own)))
        self.write('map.json', json.dumps(dict(anchor=[4., -12., 2.], bounds=[-100, -100, 300, 100], boxes=self.boxes)))
        return super().run()


@pytest.fixture
def made(tmp_path):
    return Hercules(tmp_path)


def judge(run, options=OPT):
    spec = importlib.util.spec_from_file_location('hercules_judge', os.path.join(HERE, '..', 'hercules', 'judge.py'))      # gazebo/ has a judge.py too
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.judge(run, options)


def test_a_run_that_passes(made):
    rows = judge(made.run())
    assert {n: line(rows, n) for n in range(1, 13)} == {n: 'yes' for n in range(1, 13)}
    assert line(rows, 13) == 'by hand' and answers(rows, 14) == ['']


def test_a_run_that_is_too_short(tmp_path):
    rows = judge(Hercules(tmp_path, end=600.).run())
    assert {n: line(rows, n) for n in (1, 2, 4, 5, 6)} == {n: 'yes' for n in (1, 2, 4, 5, 6)}
    assert {n: line(rows, n) for n in (3, 7, 8, 9, 10, 11, 12)} == {n: 'not shown' for n in (3, 7, 8, 9, 10, 11, 12)}


def test_a_fault_counts_in_a_short_run(tmp_path):
    made = Hercules(tmp_path, end=600.)
    made.delay(.6)
    assert answers(simulator.delay(made.run(), OPT), 8) == ['no']


@pytest.fixture
def wide(tmp_path_factory):
    """options with a border far round the made-up tracks"""
    fence = tmp_path_factory.mktemp('fence') / 'fence.yaml'
    fence.write_text(json.dumps(dict(fence_area=[[-100, -100], [100, -100], [100, 100], [-100, 100]])))
    return dict(OPT, fence=str(fence))


@pytest.mark.parametrize('scene', ['town', 'city'])
def test_nothing_has_happened_yet(tmp_path, scene, wide):
    """100 s without a link, a team or an auction: no line fails for it, and none passes"""
    made = Hercules(tmp_path, end=100., scene=scene)
    made.nothing_yet()
    rows = judge(made.run(), wide)
    said = {n: line(rows, n) for n in range(1, 15 if scene == 'city' else 14)}
    assert said.pop(13) == 'by hand' and set(said.values()) == {'not shown'}
    assert {r['answer'] for r in rows if r['line'] in range(1, 15) and r['line'] != 13} <= {'not shown', ''}
    assert not [r for r in rows if r['answer'] in ('yes', 'no')]      # the reports beside the lines too


@pytest.mark.parametrize('empty', [False, True])
def test_no_record_no_yes(tmp_path, empty, wide):
    """a run of full length; every record beside the ground truth and the settings is taken away, or emptied"""
    made = Hercules(tmp_path, scene='city')
    made.run()
    for folder, _, names in os.walk(made.path):
        for name in names:
            if name not in ('scene_profile_env.txt', 'runtime_env.txt', 'exit_reason.txt', 'gt_lio_diag.jsonl'):
                path = os.path.join(folder, name)
                open(path, 'w').close() if empty else os.remove(path)
    rows = judge(records.Run(made.path), wide)
    said = {n: line(rows, n) for n in range(1, 15)}
    assert said.pop(14) == 'yes'                                      # needs the ground truth and the border only
    assert set(said.values()) == {'not shown'}
    assert not [r for r in rows if r['answer'] == 'yes' and r['line'] != 14 and 'tilt' not in r['value']]      # the tilt, too, is in the ground truth


def test_a_cut_log_is_not_the_whole_run(made):
    log = open(os.path.join(made.path, 'launch.log')).read()
    made.write('launch.log', log[:len(log) // 2])
    looks = open(os.path.join(made.path, 'truth_subscribers.jsonl')).read().split('\n')
    made.write('truth_subscribers.jsonl', '\n'.join(looks[:20]) + '\n')
    run = made.run()
    for line, part in ((7, simulator.samples), (7, simulator.readers), (8, simulator.delay)):
        assert answers(records.tried(line, part, run, OPT), line) == ['not shown']


def test_links(made):
    text = open(os.path.join(made.path, 'link_log.csv')).read()
    made.write('link_log.csv', '\n'.join(line for line in text.split('\n') if ',robot3,robot1,' not in line))      # one direction only
    assert answers(links.links(made.run(), OPT), 1) == ['yes', 'no', 'yes']
    made.drop('link_log.csv')
    assert answers(records.tried(1, links.links, made.run(), OPT), 1) == ['not shown']


def test_first_auction_frame(made):
    made.fusion['robot1'][1]['frames']['robot3'][1] += 2.1
    assert sorted(answers(frames.first_auction_frame(made.run(), OPT), 4)) == ['no'] + ['yes'] * 5
    del made.fusion['robot1'][1]['frames']['robot3']      # never got it: also a no
    assert sorted(answers(frames.first_auction_frame(made.run(), OPT), 4)) == ['no'] + ['yes'] * 5
    made.drop('skid_merge/fusion_robot1.jsonl')
    made.fusion['robot1'] = None
    rows = records.tried(4, frames.first_auction_frame, made.run(), OPT)
    assert line(rows, 4) == 'not shown' and answers(rows, 4).count('yes') == 4      # the other two robots' frames are still judged


def test_common_frame_goes_wrong_later(made):
    made.fusion['robot2'][2]['frames']['robot1'][2] -= 2.1      # from 700 s on; right again at 720 s
    made.fusion['robot2'].append(dict(event='frames', replay_time=720., frames={q: made.frame('robot2', q) for q in ('robot1', 'robot3')}))
    run = made.run()
    assert sorted(answers(frames.common_frame(run, OPT), 9)) == ['no'] + ['yes'] * 5
    assert set(answers(frames.first_auction_frame(run, OPT), 4)) == {'yes'}
    assert all(abs(x[1]) < 1e-6 and abs(x[2]) < 1e-6 for both in frames.held(run).values() for x in both)


def test_relative_error(made):
    rows = relative_error.relative_error(made.run(), OPT)
    assert len(rows) == 6 and set(r['answer'] for r in rows) == {''} and all('largest 0.00 m' in r['value'] for r in rows)
    made.fusion['robot1'][2]['frames']['robot2'][0] += 1.5
    assert 'largest 1.50 m' in relative_error.relative_error(made.run(), OPT)[0]['value']


@pytest.mark.parametrize('gap, answer', [(.004, 'no'), (.006, 'yes')])
def test_contact(made, gap, answer):
    made.boxes.append(dict(FAR, name='wall', center=[4 + .99 / 2 + gap + .5, -12., 1.], size=[1., 4., 2.]))      # robot1 comes to x = 4 again and again
    rows = contact.contact(made.run(), OPT)
    assert answers(rows, 10) == [answer, 'yes', 'yes'] and 'to wall' in rows[0]['value']


def test_contact_with_a_turned_box_and_the_road(made):
    made.boxes += [dict(FAR, name='road', kind='road', center=[4., -12., 0.], size=[50., 50., 2.])]
    assert set(answers(contact.contact(made.run(), OPT), 10)) == {'yes'}      # what a robot drives on is no contact
    made.boxes += [dict(FAR, name='car', center=[4 + .99 / 2 + .5, -12., 1.], size=[4., 1., 2.], yaw_deg=90.)]
    assert answers(contact.contact(made.run(), OPT), 10)[0] == 'no'


def test_a_cut_truth_file_is_not_the_whole_run(made):
    made.truth = made.truth[-1000:]
    assert answers(records.tried(10, contact.contact, made.run(), OPT), 10) == ['not shown'] * 3
    made.truth = made.truth[:0]
    assert answers(records.tried(10, contact.contact, made.run(), OPT), 10) == ['not shown']


@pytest.mark.parametrize('touch', [False, True])
@pytest.mark.parametrize('cut', ['end', 'start', 'middle'])
def test_a_contact_in_a_cut_truth_file(made, touch, cut):
    """robot1 touches at 63, 126, 188 s and so on: a contact that is in the file is a no, whatever else is missing"""
    if touch:
        made.boxes.append(dict(FAR, name='wall', center=[4 + .99 / 2 + .5, -12., 1.], size=[1., 4., 2.]))
    keep = dict(end=made.t < 900, start=made.t > 100, middle=(made.t < 400) | (made.t > 500))[cut]
    made.truth = made.truth[keep]
    rows = contact.contact(made.run(), OPT)
    assert answers(rows, 10) == ['no' if touch else 'not shown', 'not shown', 'not shown'] and 'truth.bin has gaps' in rows[1]['note']
    assert all('truth.bin has gaps' in r['note'] for r in relative_error.relative_error(made.run(), OPT))


@pytest.mark.parametrize('fault', [False, True])
def test_ground_truth_that_ends_early(tmp_path, fault):
    """the drone's truth ends at 900 s, robot1's before 5 s: the drone outside at 300 s, robot2 in a house at 300 s stay a no"""
    made = Hercules(tmp_path, scene='city')
    (tmp_path / 'f.yaml').write_text(json.dumps(dict(fence_area=[[-100, -100], [100, -100], [100, 100], [-100, 100]])))
    made.boxes = [dict(FAR, center=[place('robot2', 300.)[0], place('robot2', 300.)[1], 1.], size=[3., 3., 2.])] if fault else [FAR]
    for d in made.gt:
        if fault and 300 <= d['t'] <= 301:
            d['gt']['robot3'] = [500., 0.] + d['gt']['robot3'][2:]
        if d['t'] > 900:
            del d['gt']['robot3']
        if d['t'] > 900 and not fault:
            del d['gt']['robot2']
        if d['t'] > 4:
            del d['gt']['robot1']
    run, options = made.run(), dict(OPT, fence=str(tmp_path / 'f.yaml'))
    assert answers(border.border(run, options), 14) == ['', '', 'no' if fault else 'not shown']
    assert answers(simulator.floor(run, options), 7) == ['not shown', 'no' if fault else 'not shown', 'no' if fault else 'not shown']


@pytest.mark.parametrize('fault', [False, True])
def test_a_fault_in_a_cut_log(made, fault):
    made.write('launch.log', 'largest delay behind the simulator 9.0 s\nlargest delay behind the simulator %.2f s\n' % (.7 if fault else .01) + ('DATA LOST\n' if fault else ''))
    made.write('truth_subscribers.jsonl', ''.join(json.dumps(dict(wall_s=10. * k, ok=not fault, readers=[])) + '\n' for k in range(20)))
    run = made.run()
    for line, part in ((7, simulator.samples), (7, simulator.readers), (8, simulator.delay)):
        assert answers(records.tried(line, part, run, OPT), line) == ['no' if fault else 'not shown']


def test_floor(made):
    """the made-up map: one house, robot1's circle inside it by 0.9 m at most, then by 1.1 m"""
    for depth, answer in ((.9, 'yes'), (1.1, 'no')):
        made.boxes = [dict(FAR, center=[4 - depth + 10., -12., 1.], size=[20., 100., 2.])]
        run = made.run()
        assert answers(simulator.floor(run, OPT), 7) == ['', '', '']      # the town: a report
        run.scene = 'city'
        assert answers(simulator.floor(run, OPT), 7)[0] == answer
    assert simulator.off_floor((-3., 5.), (0, 0, 10, 10), ()) == 3.
    assert abs(simulator.off_floor((0., 0.), (-9, -9, 9, 9), [dict(FAR, center=[0., 0., 0.], size=[4., 2., 1.], yaw_deg=30.)]) - 1.) < 1e-9


def test_samples_and_readers(made):
    run = made.run()
    assert answers(simulator.samples(run, OPT) + simulator.readers(run, OPT), 7) == ['yes', 'yes']
    made.add('launch.log', 'SIMULATOR GONE\n')
    made.add('truth_subscribers.jsonl', json.dumps(dict(wall_s=1010., ok=False, readers=[['/truth', '/planner', '']])) + '\n')
    run = made.run()
    rows = simulator.samples(run, OPT) + simulator.readers(run, OPT)
    assert answers(rows, 7) == ['no', 'no'] and '/planner' in rows[1]['note']
    made.drop('truth_subscribers.jsonl')
    assert answers(records.tried(7, simulator.readers, made.run(), OPT), 7) == ['not shown']


def test_delay(made):
    made.delay(.5)
    assert answers(simulator.delay(made.run(), OPT), 8) == ['no']
    made.write('launch.log', 'nothing about it\n')
    assert answers(records.tried(8, simulator.delay, made.run(), OPT), 8) == ['not shown']


def test_near_points_are_a_report(made):
    made.add('launch.log', ''.join('drone LiDAR points nearer than 0.75 m in the air so far: %d\n' % n for n in (0, 12, 34)))
    rows = simulator.near_points(made.run(), OPT)
    assert [r['answer'] for r in rows] == [''] and rows[0]['value'].startswith('34 ')
    made.write('launch.log', 'nothing about it\n')
    assert [r['answer'] for r in records.tried('drone, sees itself', simulator.near_points, made.run(), OPT)] == ['not shown']


def test_border(made):
    square = lambda x: [[-20, -30], [x, -30], [x, 10], [10, -10], [-20, 10]]      # with a dent from above
    for x, answer in ((40, 'yes'), (27.5, 'no')):      # the drone comes to x = 28
        made.write('fence.yaml', json.dumps(dict(fence_area=square(x))))
        rows = border.border(made.run(), dict(OPT, fence=os.path.join(made.path, 'fence.yaml')))
        assert answers(rows, 14) == ['', '', answer]
    assert border.inside((10, 0), square(40)) < 0 < border.inside((10, -20), square(40))


def test_the_city_has_its_border():
    import yaml
    area = yaml.safe_load(open(border.FENCE))['fence_area']
    assert border.inside((-115.5, 33.5), area) > 10 and border.inside((300, 0), area) < 0      # the anchor, and a place far away
