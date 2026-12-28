"""Reads the records of one run folder. Every other program here gets its data from this file.

The interface of the evaluation
  judge(run, options) -> a list of rows, made with row(line, answer, value, limit, note)
    line     1 to 14, the lines of ../CLAUDE.md section 5; a name instead of a number is a report beside them
    answer   'yes' | 'no' | 'not shown' (a record, a mesh or the length is missing) | 'by hand' (a person has to look)
             | 'not measured' (this simulator does not give it; it does not count) | '' (a report, no answer)
  A line may have several rows, one per robot or pair. The line is 'no' if one row is no; else the worst of the others.
  A record that is missing raises Missing(file); judge_run.py makes 'not shown' of it, never 'yes'.
  options    length_s (1000): the length a run must have, counted from its start; mesh, map, fence: files given by hand
Python 3.8 with NumPy 1.17 and SciPy 1.3, as in the exploration image."""
import json
import math
import os
import re

import numpy as np
from scipy.spatial.transform import Rotation

LINES = {      # the words of ../CLAUDE.md section 5; where the simulators differ: (Gazebo, HERCULES)
    1: 'Every pair of robots exchanged messages',
    2: 'Every robot reached the anchor, or the team was whole before',
    3: ('No accepted registration between robots is wrong by 2 m or more', 'No registration in any robot\'s graph is wrong by 2 m or more'),
    4: 'At the first auction all hold the same team, and every teammate\'s place in every robot\'s frame is wrong by less than 2 m',
    5: 'One first auction of the whole team, with all robots',
    6: 'No robot leaves the anchor for a region before the whole team is joined',
    7: ('No fall (45 deg), no dead program', 'No fall (45 deg), no dead program, no lost simulator sample, ground truth read only by the allowed readers'),
    8: 'The stack is never 0.5 s (simulated) or more behind the simulator',
    9: 'From the first auction to the end every teammate\'s place in every robot\'s frame is wrong by less than 2 m',
    10: 'No contact with a wall, rock, building, car or object',
    11: 'Every robot\'s corrected position, as published at that time, is wrong by less than 2 m at all times',
    12: 'Standing with a region, or with a start or target refused: less than 20 s in all per robot',
    13: 'No robot stands for good before the end while it still has targets, and none is sent home by its planner',
    14: ('Every robot stays inside the fence', 'The drone never crosses the border'),
}


def words(line, simulator):
    return LINES[line] if isinstance(LINES[line], str) else LINES[line][simulator == 'hercules']


ANSWERS = ('no', 'not shown', 'by hand', 'yes', 'not measured')   # the worst first

# the LiDAR in the model frame of each platform (x, y, z), as the launch files place it
MOUNT = {'scout': (0, 0, .4877), 'husky': (0, 0, .4877), 'anymal_c': (.25, 0, .45), 'go1': (.15, 0, .12), 'drone': (0, 0, -.20)}
MOUNT_HERCULES = {'hercules_husky': (0, 0, .45), 'hercules_go2': (0, 0, .15), 'drone': (0, 0, .15)}
PLANAR_DRONE = (0, 0, -.12)
NAME = {'scout': 'Scout', 'anymal_c': 'ANYmal', 'drone': 'drone', 'husky': 'Husky', 'go1': 'Go1', 'hercules_husky': 'Husky', 'hercules_go2': 'Go2'}


class Missing(Exception):
    """A record this answer needs is not there, or holds nothing that can be used. word: 'missing' or 'empty' (there, with 0 bytes)"""

    def __init__(self, what, word='missing'):
        super().__init__('%s: %s' % (word, what))


def row(line, answer, value='', limit='', note=''):
    if answer not in ANSWERS and answer != '':   # '' = a report without an answer
        raise ValueError(answer)
    return dict(line=line, answer=answer, value=value, limit=limit, note=note)


def matrix(rotation):
    """SciPy before 1.4 names it as_dcm."""
    return rotation.as_matrix() if hasattr(rotation, 'as_matrix') else rotation.as_dcm()


def pose6(v, degrees=True):
    """x y z roll pitch yaw -> 4x4; degrees as in gt_lio_diag.jsonl, radians as in the logs of the merge"""
    T = np.eye(4)
    T[:3, :3] = matrix(Rotation.from_euler('xyz', v[3:6], degrees=degrees))
    T[:3, 3] = v[:3]
    return T


def pose6_rad(v):
    return pose6(v, degrees=False)


def jl(path):
    """The JSON lines of a file; a missing file gives [], bad or cut lines are left out."""
    out = []
    if os.path.exists(path):
        with open(path, errors='replace') as f:
            for line in f:
                if line.startswith('{'):
                    try:
                        out.append(json.loads(line))
                    except ValueError:
                        pass
    return out


def _env(path):
    if not os.path.exists(path):
        return {}
    return dict(line.rstrip('\n').split('=', 1) for line in open(path, errors='replace') if '=' in line)


class Run:
    """One run folder. Nothing in it is changed."""

    def __init__(self, folder):
        self.path = os.path.abspath(folder)
        self.env = _env(self.path_to('scene_profile_env.txt'))
        self.exit = _env(self.path_to('exit_reason.txt'))
        if not self.env:
            raise Missing('scene_profile_env.txt')
        self.simulator = 'hercules' if _env(self.path_to('runtime_env.txt')).get('SIMULATOR') == 'HERCULES' else 'gazebo'
        self.scene = self.env.get('SKID_SCENE', 'campus').replace('hercules_', '')
        self.robots = ['robot%d' % n for n in range(1, int(self.env.get('SKID_ROBOT_COUNT') or 3) + 1)]
        self.platform, self.name, self.mount = {}, {}, {}
        table = dict(MOUNT, **(MOUNT_HERCULES if self.simulator == 'hercules' else {}))
        if self.simulator == 'gazebo' and self.env.get('SKID_DRONE_MODE', 'planar') != 'aerial':
            table['drone'] = PLANAR_DRONE
        for r in self.robots:
            p = self.env.get('SKID_R%s_PLATFORM' % r[5:])
            if not p:
                raise Missing('SKID_R%s_PLATFORM in scene_profile_env.txt' % r[5:])
            same = sum(q == p for q in self.platform.values())
            self.platform[r], self.name[r] = p, NAME.get(p, p) + (' %d' % (same + 1) if same else '')
            if p in table:
                self.mount[r] = np.array(table[p], float)
        self._jl, self._tracks, self._gt, self._W = {}, {}, None, None

    def path_to(self, name):
        return os.path.join(self.path, name)

    def has(self, name):
        return os.path.exists(self.path_to(name)) and os.path.getsize(self.path_to(name)) > 0

    def need(self, name):
        if not self.has(name):
            raise Missing(name, 'empty' if os.path.exists(self.path_to(name)) else 'missing')
        return self.path_to(name)

    def jl(self, name, must=False):
        if must:
            self.need(name)
        if name not in self._jl:
            self._jl[name] = jl(self.path_to(name))
        return self._jl[name]

    def text(self, name):
        return open(self.need(name), errors='replace').read()

    @property
    def gt(self):
        """gt_lio_diag.jsonl, 2 Hz: t, gt (true model pose), lio (the robot's own odometry) per robot; sorted by t"""
        if self._gt is None:
            self._gt = sorted((d for d in self.jl('gt_lio_diag.jsonl', must=True) if 't' in d), key=lambda d: d['t'])
            if not self._gt:
                raise Missing('ground truth in gt_lio_diag.jsonl')
        return self._gt

    @property
    def end(self):
        return self.gt[-1]['t']

    @property
    def start(self):
        try:
            return float(self.exit.get('run_start_sim_s', 0))
        except ValueError:
            return 0.

    def track(self, r, what='gt'):
        """(times, poses x y z roll pitch yaw in deg) of one robot"""
        if (r, what) not in self._tracks:
            rows = [(d['t'], d[what][r]) for d in self.gt if r in d.get(what, {}) and len(d[what][r]) >= 6]
            if not rows:
                raise Missing('%s of %s in gt_lio_diag.jsonl' % ('ground truth' if what == 'gt' else 'odometry', r))
            self._tracks[r, what] = np.array([a for a, _ in rows]), np.array([b[:6] for _, b in rows], float)
        return self._tracks[r, what]

    @property
    def W(self):
        """World pose of each robot's odometry frame: true LiDAR pose x odometry^-1 at the first record that has both. The mount counts:
        without it the ANYmal's frame would be 0.25 m off."""
        if self._W is None:
            self._W = _Worlds(self)
        return self._W


class _Worlds(dict):
    """worked out when a robot is asked for, so that one without records does not stop the others"""

    def __init__(self, run):
        super().__init__()
        self.run = run

    def __missing__(self, r):
        run = self.run
        d = next((d for d in run.gt if r in d.get('gt', {}) and r in d.get('lio', {})), None)
        if d is None or r not in run.mount:
            raise Missing('odometry beside the ground truth of %s' % r if d is None else 'the LiDAR\'s place on %s' % run.platform.get(r, r))
        S = np.eye(4)
        S[:3, 3] = run.mount[r]
        self[r] = pose6(d['gt'][r]) @ S @ np.linalg.inv(pose6(d['lio'][r]))
        return self[r]


TAIL_S = 10.     # a record that is written all the time goes on to the end of the run, within this


def whole(run, options, robot=None):
    """Is the run as long as it must be? The records end up to a second beside the stop. With a robot: does its ground truth go on to the end too?
    Ask this only before a yes, or before a no for something that has not happened. A fault that is in the record is a no at any length."""
    return run.end - run.start >= options.get('length_s', 1000) - 1 and (robot is None or run.track(robot)[0][-1] >= run.end - TAIL_S)


def why_not(run, options, robot):
    """the words for a 'not shown' of whole(run, options, robot)"""
    return 'the run is too short' if not whole(run, options) else 'its ground truth ends at %.0f s' % run.track(robot)[0][-1]


def log_times(run):
    """[(real, simulated)] from the lines of launch.log that carry both"""
    return [(float(a), float(b)) for a, b in re.findall(r'\[(\d{10}\.\d+), (\d+\.\d+)\]', run.text('launch.log'))]


def auctions(run, r):
    """one robot's own log: team events [(t, teammates held)], rounds [(t, number, reason, teammates held then)], the time of its last line"""
    held, teams, rounds, last = 0, [], [], 0.
    for e in run.jl('coop_cbba_%s.jsonl' % r, must=True):
        last = max(last, e.get('stamp_s', 0.))
        if e.get('event') == 'team':
            held = e['data'].get('mates', 0)
            teams.append((e['stamp_s'], held))
        if e.get('event') == 'round':
            rounds.append((e['stamp_s'], e['data'].get('round'), e['data'].get('reason'), held))
    return teams, rounds, last


def first_team_auction(run):
    """(the time every robot is in an auction round that it entered holding the whole team, or None; per robot: team events, rounds)"""
    per = {r: auctions(run, r)[:2] for r in run.robots}
    times = [next((t for t, _, _, h in rounds if h == len(run.robots) - 1), None) for _, rounds in per.values()]
    return (max(times) if None not in times else None), per


def auctions_whole(run):
    """do the auction logs of all robots go on to the end? Only then is an auction that is not in them one that did not take place"""
    return all(auctions(run, r)[2] >= run.end - TAIL_S for r in run.robots)


def distance(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def tried(line, function, *args):
    """the rows of function(*args), or 'not shown' with the name of the record it missed. line: the line or lines it answers"""
    try:
        return list(function(*args))
    except Missing as e:
        return [row(n, 'not shown', '', '', str(e)) for n in (line if isinstance(line, (tuple, list)) else [line])]


def each_robot(run, line, function):
    """the rows of function(r) for every robot; a missing record of one does not hide what the records of the others show"""
    return [x for r in run.robots for x in tried(line, function, r)]
