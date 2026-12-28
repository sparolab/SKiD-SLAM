"""A made-up run folder for the tests: three robots of the campus that drive round, meet at the anchor and pass every line. Each test then changes one thing."""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', d) for d in ('common', 'gazebo', '')]
sys.dont_write_bytecode = True
ROBOTS = ('robot1', 'robot2', 'robot3')
ANCHOR = (4., -12.)
MOUNT = {'robot1': (0, 0, .4877), 'robot2': (.25, 0, .45), 'robot3': (0, 0, -.20)}
UNIT = [[1., 0, 0, 0], [0, 1., 0, 0], [0, 0, 1., 0], [0, 0, 0, 1.]]


def place(r, t):
    """the true model position: round circles of 5 m that begin near the anchor, 0.5 m/s, never turning"""
    k, a = ROBOTS.index(r), .1 * t
    return [ANCHOR[0] + 12 * k + 5 * math.cos(a) - 5, ANCHOR[1] + 5 * math.sin(a), [1., 1.5, 3.][k], 0., 0., 0.]


class Made:
    def __init__(self, folder, end=1010., scene='campus'):
        self.path, self.end = str(folder), end
        times = [.5 * i for i in range(2, int(2 * end) + 1)]
        start = {r: place(r, times[0]) for r in ROBOTS}
        self.gt = [dict(t=t, gt={r: place(r, t) for r in ROBOTS}, lio={r: [a - b for a, b in zip(place(r, t), start[r])] for r in ROBOTS}) for t in times]
        self.start = {r: [start[r][k] + MOUNT[r][k] for k in range(3)] for r in ROBOTS}      # where each odometry begins: the LiDAR's first place
        self.write('scene_profile_env.txt', 'SKID_SCENE=%s\nSKID_ROBOT_COUNT=3\nSKID_R1_PLATFORM=scout\nSKID_R2_PLATFORM=anymal_c\nSKID_R3_PLATFORM=drone\nSKID_DRONE_MODE=aerial\n' % scene)
        self.write('runtime_env.txt', 'DISPLAY=:98\n')
        self.write('exit_reason.txt', 'reason=automatic STOP\nlast_sim_time_s=%d\nrun_start_sim_s=7\n' % end)
        self.write('launch.log', ''.join('[ INFO] [%.3f, %.3f]: a line\n' % (1.8e9 + 5 * t, t) for t in (10., .5 * end, end)))
        self.write('link_log.csv', 't,src,dst,name,bytes,delivered\n' + ''.join('%d,%s,%s,keyframe,100,1\n' % (t, a, b) for t in (50, 900) for a in ROBOTS for b in ROBOTS if a != b) + '%d,robot1,robot2,meet_state,39,1\n' % (end - 1))
        self.write('link_state.csv', 't,src,dst,up,rssi_dbm\n' + ''.join('5,%s,%s,1,-50\n' % (a, b) for a in ROBOTS for b in ROBOTS if a != b))
        self.cbba, self.radio, self.events, self.fusion, self.planner = {}, {}, {}, {}, {}
        for r in ROBOTS:
            mates = [q for q in ROBOTS if q != r]
            self.cbba[r] = [dict(event='team', stamp_s=240., data=dict(mates=2)), dict(event='round', stamp_s=250., data=dict(round=1, reason='ready'))] \
                + [dict(event='state', stamp_s=float(t), data=dict(key='robot1:1:1')) for t in range(251, int(end))]
            self.radio[r] = [dict(event='wait_start', sim_s=100., cause='')] + [dict(event='state', sim_s=float(t), arrival_mode=0) for t in range(8, int(end))] \
                + [dict(event='whole_team_release', sim_s=241., cause='team_joined')]
            self.events[r] = [dict(event='cross', cross_id=0, target_robot_id=r, source_robot_id=mates[0], replay_time=200., X_target=UNIT, X_source=UNIT, T=self.frame(r, mates[0], 4)),
                              dict(event='cross_verdict', cross_id=0, accepted=True)]
            self.fusion[r] = [dict(event='pcm', cross_id=0, replay_time=200.)] + [dict(event='frames', replay_time=t, frames={q: self.frame(r, q) for q in mates}) for t in (240., 700.)]
            self.planner[r] = [dict(event='goal', sim_s=300.)]

    def frame(self, r, q, size=6):
        """robot q's odometry frame in r's: a shift, because nobody turns. size 6: x y z roll pitch yaw; 4: a matrix"""
        d = [b - a for a, b in zip(self.start[r], self.start[q])]
        return d + [0., 0., 0.] if size == 6 else [UNIT[k][:3] + [d[k]] for k in range(3)] + [UNIT[3]]

    def write(self, name, text):
        path = os.path.join(self.path, name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write(text)

    def add(self, name, text):
        with open(os.path.join(self.path, name), 'a') as f:
            f.write(text)

    def drop(self, name):
        os.remove(os.path.join(self.path, name))

    def stop(self, r, t0, t1):
        """robot r stands from t0 to t1: truth and odometry keep the values of t0"""
        still = next(d for d in self.gt if d['t'] >= t0)
        for d in self.gt:
            if t0 <= d['t'] <= t1:
                d['gt'][r], d['lio'][r] = still['gt'][r], still['lio'][r]

    def run(self):
        """writes what is left and opens it"""
        lines = lambda rows: ''.join(json.dumps(x) + '\n' for x in rows)
        self.write('gt_lio_diag.jsonl', lines(self.gt))
        for r in ROBOTS:
            for name, rows in (('coop_cbba_%s.jsonl', self.cbba), ('%s_rssi_inlet.jsonl', self.radio), ('skid_merge/events_%s.jsonl', self.events),
                               ('skid_merge/fusion_%s.jsonl', self.fusion), ('%s_gbplanner_waypoints.jsonl', self.planner)):
                if rows[r] is not None:        # None: this record is missing
                    self.write(name % r, lines(rows[r]))
        from records import Run
        return Run(self.path)


def answers(rows, line):
    return [x['answer'] for x in rows if x['line'] == line]


def line(rows, n):
    """the answer of the whole line, as judge_run.py gives it"""
    from judge_run import answer_of
    return answer_of([x for x in rows if x['line'] == n])
