"""The programs of hercules/, common/links.py and common/frames.py on made-up records: a run that passes, one that fails its line, one with the record missing."""
import importlib.util
import json
import os
import sys

import numpy as np
import pytest
from made_run import HERE, ROBOTS, Made, answers, place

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
        self.write('truth_subscribers.jsonl', ''.join(json.dumps(dict(ok=True, readers=[['/truth', '/bridge', 'scoring log']])) + '\n' for _ in range(100)))
        self.delay(.01)
        self.boxes = [FAR]
        self.t = np.round(np.arange(1, end + .05, .1), 1)
        self.truth = np.zeros((len(self.t), 40))
        self.truth[:, 0] = np.round(self.t * 1e9)
        for k, r in enumerate(ROBOTS):
            self.truth[:, 1 + 13 * k:4 + 13 * k] = [place(r, t)[:3] for t in self.t]
            self.truth[:, 7 + 13 * k] = 1.

    def delay(self, seconds):
        self.add('launch.log', ''.join('largest delay behind the simulator %.3f s\n' % x for x in (9., .01, seconds)))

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


def the(rows, line):
    """one answer for a line, as judge_run.py makes it"""
    return min((a for a in answers(rows, line) if a), key=records.ANSWERS.index)


def test_a_run_that_passes(made):
    rows = judge(made.run())
    assert {n: the(rows, n) for n in range(1, 13)} == {n: 'yes' for n in range(1, 13)}
    assert the(rows, 13) == 'by hand' and answers(rows, 14) == ['']


def test_a_run_that_is_too_short(tmp_path):
    rows = judge(Hercules(tmp_path, end=600.).run())
    assert {n: the(rows, n) for n in (1, 2, 4, 5, 6)} == {n: 'yes' for n in (1, 2, 4, 5, 6)}
    assert {n: the(rows, n) for n in (3, 7, 8, 9, 10, 11, 12)} == {n: 'not shown' for n in (3, 7, 8, 9, 10, 11, 12)}


def test_a_fault_counts_in_a_short_run(tmp_path):
    made = Hercules(tmp_path, end=600.)
    made.delay(.6)
    assert answers(simulator.delay(made.run(), OPT), 8) == ['no']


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
    assert answers(records.tried(4, frames.first_auction_frame, made.run(), OPT), 4) == ['not shown']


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
    assert answers(records.tried(10, contact.contact, made.run(), OPT), 10) == ['not shown']
    made.truth = made.truth[:0]
    assert answers(records.tried(10, contact.contact, made.run(), OPT), 10) == ['not shown']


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
    made.add('truth_subscribers.jsonl', json.dumps(dict(ok=False, readers=[['/truth', '/planner', '']])) + '\n')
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
