"""hercules/drone_report.py on a made-up drone: 14 straight paths, flown with a lag of 0.7 s and a delay of 0.1 s; then one thing changed at a time."""
import json
import os
import sys

import numpy as np
import pytest
from made_run import HERE

sys.path.append(os.path.join(HERE, '..', 'hercules'))
import records
from drone_report import BRAKING, STUCK, drone_report

ENV = 'SKID_SCENE=hercules_town\nSKID_ROBOT_COUNT=3\nSKID_R1_PLATFORM=hercules_husky\nSKID_R2_PLATFORM=hercules_go2\nSKID_R3_PLATFORM=drone\n'
ON = 'SKID_AERIAL_COMMAND_LOG=on\nSKID_AERIAL_EARLY_BRAKING=on\nSKID_AERIAL_ESCAPE_BY_TIME=on\n'
DT = .02


class Drone:
    def __init__(self, lag=.7):
        noise = np.random.default_rng(1)
        self.t, self.x, self.env = 20., 0., ENV + ON
        self.events, self.log, self.sent, self.truth, self.own = [dict(stamp=5., event='escape_by_time_on', reason='')], [], [], [], []
        self.told, self.way, self.coop, self.radio = [dict(event='early_braking_on')], [dict(sim_s=1., event='x')], [dict(stamp_s=1., event='x', data={})], [dict(event='state', sim_s=1.)]
        v = out = 0.
        late = [0.] * 6
        smooth, slope = lambda z: 3 * z * z - 2 * z ** 3, lambda z: 6 * z * (1 - z) / 1.8
        for _ in range(14):
            self.event('trajectory_activated')
            self.event('trajectory_command_started', 'length=3_duration=6.8')
            p = round(self.x, 3)
            for i in range(440):
                u = i * DT
                up, down = min(u / 1.8, 1), min(max((u - 5.) / 1.8, 0), 1)
                speed, change = (.6 * (smooth(up) - smooth(down)), .6 * (slope(up) * (u < 1.8) - slope(down) * (5. < u < 6.8))) if u < 6.8 else (0., 0.)
                p += speed * DT
                want = np.clip(np.clip(speed + 1.2 * (p - self.x), -.6, .6) + .7 * change, -.6, .6)
                out += np.clip(want - out, -.016, .016)
                late = late[1:] + [out]
                v += (late[0] - v) * DT / lag
                self.x += v * DT
                self.row(p, speed, change, out, v + noise.normal(0, .02))
                if i == 400:
                    self.event('arrival')

    def event(self, what, reason='', t=None, **more):
        self.events.append(dict(stamp=self.t if t is None else t, event=what, reason=reason, **more))

    def row(self, p, speed, change, out, v):
        t = round(self.t, 3)
        self.log += [dict(t=t, k='setpoint', p=[p, 0, 2.], v=[round(speed, 5), 0, 0], a=[round(change, 5), 0, 0]), dict(t=t, k='command')]
        self.sent.append(dict(t=t, phase='fly', c=[out, 0, 0, 0], sent=[round(out, 5), 0, 0], tracking=True, fresh=True))
        self.truth.append((t, v))
        self.own.append((t, self.x))
        self.t += DT

    def rest(self, seconds):
        for _ in range(int(round(seconds / DT))):
            self.row(self.x, 0., 0., 0., 0.)

    def blocked(self, seconds, refused_until=None):
        """at rest with the start refused; an attempt every second until refused_until"""
        a = self.t
        self.event('goal_rejected', 'start_not_observed_body_free_or_agl')
        self.rest(seconds)
        self.way += [dict(sim_s=x, event='start_blocked_body_state') for x in np.arange(a, self.t, 5.)]
        for x in np.arange(a + .3, a + (refused_until or seconds), 1.):
            self.event('rim_escape_refused', 'blocked_voxel_too_deep_in_body;depth=0.17', round(x, 2))
        return a

    def report(self, folder):
        self.event('goal_input_timing')
        self.events.sort(key=lambda e: e['stamp'])
        folder = str(folder)
        for name, rows in (('robot3_aerial_events', self.events), ('robot3_aerial_commands', self.log), ('drone_command_sent', self.sent), ('robot3_early_braking', self.told),
                           ('robot3_gbplanner_waypoints', self.way), ('coop_cbba_robot3', self.coop), ('robot3_rssi_inlet', self.radio),
                           ('gt_lio_diag', [dict(t=self.truth[0][0], gt={}, lio={}), dict(t=self.truth[-1][0], gt={}, lio={})])):
            if rows is not None:
                with open(os.path.join(folder, name + '.jsonl'), 'w') as f:
                    f.write(''.join(json.dumps(r) + '\n' for r in rows))
        for name, text in (('scene_profile_env.txt', self.env), ('runtime_env.txt', 'SIMULATOR=HERCULES\n'), ('start_poses.env', 'SKID_R3_X=0\nSKID_R3_YAW=0.0\n'),
                           ('state_robot3.csv', 'h\n' + ''.join('%d,%.5f,0,2.15,0,0,0,1\n' % (t * 1e9, x) for t, x in self.own[::5]))):
            with open(os.path.join(folder, name), 'w') as f:
                f.write(text)
        q = np.zeros((len(self.truth), 40))
        q[:, 0], q[:, 34] = [t * 1e9 for t, _ in self.truth], [v for _, v in self.truth]
        q.tofile(os.path.join(folder, 'truth.bin'))
        return records.tried('drone', drone_report, records.Run(folder), {})


def answer(rows, line, words):
    return [r['answer'] for r in rows if r['line'] == line and words in r['note'] + r['value']]




def test_all_in_order(tmp_path):
    rows = Drone().report(tmp_path)
    assert answer(rows, BRAKING, '') == ['yes'] * 4
    assert answer(rows, STUCK, '') == ['not shown'] * 2
    assert answer(rows, 'drone, records', '') == ['yes']
    assert 'lag 0.70 s' in rows[0]['value'] or 'lag 0.75 s' in rows[0]['value'] or 'lag 0.65 s' in rows[0]['value']


def test_another_drone_is_not_judged(tmp_path):
    rows = Drone(lag=1.3).report(tmp_path)
    assert answer(rows, BRAKING, 'the switch was made for') == ['no'] and answer(rows, BRAKING, 'way past the goal') == ['']


def test_too_many_stops(tmp_path):
    d = Drone()
    for e in [e for e in d.events if e['event'] == 'arrival'][:3]:
        e.update(event='replan_required', reason='tracking_error_replan')
    assert answer(d.report(tmp_path), BRAKING, 'off the path') == ['no']


def test_a_flight_that_ends_without_an_event(tmp_path):
    """the drone then stands for 100 s: that time is no flight and must not make the rate of stops look better"""
    d = Drone()
    ends = [e for e in d.events if e['event'] == 'arrival']
    d.events.remove(ends[-1])
    d.rest(100)
    for e in ends[2:10:2]:
        e.update(event='replan_required', reason='tracking_error_replan')
    assert answer(d.report(tmp_path), BRAKING, 'off the path') == ['no']


@pytest.mark.parametrize('fresh, wanted', [(True, 'no'), (False, 'yes')])
def test_a_step_to_zero(tmp_path, fresh, wanted):
    d = Drone()
    i = next(i for i, e in enumerate(d.sent) if e['t'] > 30 and e['sent'][0] > .5)
    for e in d.sent[i:i + 6]:
        e.update(sent=[0, 0, 0], c=[0, 0, 0, 0], fresh=fresh)
    x = 0.
    for e in d.sent[i + 6:]:      # and up again as fast as is allowed
        x += .016
        if x >= e['sent'][0]:
            break
        e.update(sent=[round(x, 5), 0, 0], c=[x, 0, 0, 0])
    assert answer(d.report(tmp_path), BRAKING, 'the commands sent') == [wanted]


def test_blocked_and_silent(tmp_path):
    d = Drone()
    d.blocked(15)
    rows = d.report(tmp_path)
    assert answer(rows, STUCK, 'start blocked') == ['yes'] and answer(rows, STUCK, 'no "stuck" said') == ['no']


def test_blocked_for_less_than_ten_seconds(tmp_path):
    d = Drone()
    d.blocked(9)
    assert answer(d.report(tmp_path), STUCK, 'no "stuck" said') == []


def test_stuck_is_said_and_the_region_given_back(tmp_path):
    for back, wanted in ((True, 'yes'), (False, 'no')):
        d = Drone()
        a = d.blocked(30)
        d.event('stuck', 'depth=0.17', a + 10.3)
        d.coop += [dict(stamp_s=x, event='state', data=dict(key='k')) for x in np.arange(a - 5, a + 10.3 if back else d.t, 1.)]
        d.coop += [dict(stamp_s=a + 10.4, event='region_end', data=dict(why='stuck'))] if back else []
        folder = tmp_path / wanted
        folder.mkdir()
        rows = d.report(folder)
        assert answer(rows, STUCK, 'a region: ') == [wanted] and answer(rows, STUCK, 'no "stuck" said') == []


def test_a_drone_that_has_not_flown_yet(tmp_path):
    d = Drone()
    d.events, d.log, d.sent, d.truth, d.own, d.t, d.x = d.events[:1], [], [], [], [], 20., 0.
    d.rest(80)
    for e in d.sent:
        e['phase'] = 'ground'
    rows = d.report(tmp_path)
    assert {r['answer'] for r in rows if r['line'] in (BRAKING, STUCK)} <= {'not shown', ''}


def test_a_fault_beside_a_missing_record(tmp_path):
    d = Drone()
    d.blocked(15)
    d.told = None      # the early-braking log is not there
    rows = d.report(tmp_path)
    assert answer(rows, STUCK, 'no "stuck" said') == ['no'] and answer(rows, BRAKING, '') == ['not shown']


def test_a_truth_file_with_a_gap(tmp_path):
    d = Drone()
    d.truth = [x for x in d.truth if not 60 < x[0] < 100]
    d.truth.append((d.t, 0.))
    rows = d.report(tmp_path)
    assert answer(rows, BRAKING, 'the lag;') == ['not shown'] and answer(rows, BRAKING, 'off the path') == ['']


def test_no_attempt_in_time(tmp_path):
    d = Drone()
    d.blocked(5)
    d.events = [e for e in d.events if e['event'] != 'rim_escape_refused']
    assert answer(d.report(tmp_path), STUCK, 'start blocked') == ['no']


@pytest.mark.parametrize('switch, volume, wanted', [(True, 'local_hits=0;shared_hits=0;unknown=0', []), (True, 'local_hits=0;shared_hits=0;unknown=2', ['no']),
                                                    (False, 'local_hits=0;shared_hits=0;unknown=0', ['no'])])
def test_a_start_refused_for_its_height_only(tmp_path, switch, volume, wanted):
    """above a car: nothing is in the body volume, so with SKID_DRONE_NEARBY_GROUND=on the drone climbs and has no wall to leave"""
    d = Drone()
    d.events += [dict(stamp=5., event='nearby_ground_on', reason='', goal_id=0)] if switch else []
    for k in range(10):            # the bridge sends its goal again every 0.2 s
        d.event('goal_rejected', 'start_not_observed_body_free_or_agl', goal_id=100 + k)
        d.event('body_collision_detail', volume, goal_id=100 + k)
        d.rest(.2)
    d.event('below_band_climb_started', 'from_z=3.5;to_z=4.75;duration=4.1', goal_id=110)
    d.rest(5)
    assert answer(d.report(tmp_path), STUCK, 'start blocked') == wanted


def test_switch_off_and_records_missing(tmp_path):
    d = Drone()
    d.env = ENV + ON.replace('ESCAPE_BY_TIME=on', 'ESCAPE_BY_TIME=off')
    assert answer(d.report(tmp_path), STUCK, 'was off') == ['not shown']
    d.env = ENV
    assert [r['answer'] for r in d.report(tmp_path)] == ['not shown']
    d.env = ENV + ON
    d.sent = []
    assert [r['answer'] for r in d.report(tmp_path)] == ['not shown']
