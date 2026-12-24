"""The inputs of every robot's coop_node over a window of a stored exploration run, as one timeline (no ROS).

Used by the two drivers of the coop_node A/B replay (drive_ros1.py, drive_ros2.py) so that the ROS 1 and the ROS 2 node
get the same messages at the same simulated times. What is taken from the run (read-only):
  coop_known_<r>.bin        each robot's announced cells (coop_view's log: stamp, n, n x (x y z k) float32)
  coop_cbba_<r>.jsonl       the start line (the node's parameters), the state lines (x, y, hold, guided at 1 Hz) and
                            the first meeting_map_state (when the merge reported the join)
  coop_view_<r>.jsonl       the joins (mate, stamp, own_from_mate)
  coop_status_<r>.jsonl     the announced speed
What coop_view did between them (the teammates' backlog at the join, then each message as it comes, the mate frames
every 2 s, the mate poses) is coop_view's own ROS-free logic (skid_coop.coop_logic.CoopView), run here.
Not in the run, so not replayed: registered_scan (no terrain layers), planner and ART status, the RF links. The robots'
z is 0 (the state lines have x, y only). The link is ideal: the drivers hand every skid/out message of a robot to its
teammates at the next input slot.

Time grid (integer nanoseconds): the clock is set to t0 before the nodes start; then for k = 0, 1, ...
  tick slot   t0 + 0.2 k + 0.01 s   (the nodes' 0.2 s timers fire here, never on a boundary)
  input slot  t0 + 0.2 k + 0.11 s   (every input of this timeline, and the relayed link messages)
A message whose recorded time falls in (previous input slot, this input slot] is sent at this input slot, stamped with
the slot's time.
"""
import bisect
import json
import os
import struct
import sys

import numpy as np

_ROS1_COOP = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'envs', 'common', 'ros1',
                          'skid_coop', 'src')
sys.path.insert(0, os.path.abspath(_ROS1_COOP))
from skid_coop import coop_logic as C  # noqa: E402

NS = 1000000000
TICK_NS = 200000000
TICK_OFF_NS = 10000000
INPUT_OFF_NS = 110000000

# coop_node parameters that the start line records (name in the line -> parameter name and type)
START_PARAMS = ['keep_while_progressing', 'no_exhausted_pin', 'way_progress', 'continue_deadline', 'continue_rekey',
                'gain_envelope', 'consumed_confirm_plans', 'air_band_top_m', 'agreed_region', 'idle_round', 'idle_gap',
                'meet_approach', 'giveback_zone', 'meeting_join', 'target_spacing', 'heard_only', 'consumed_seen',
                'unreachable_giveback', 'unreachable_k', 'unreachable_no_path_s', 'unreachable_margin_m',
                'unreachable_block_s', 'meet_mode', 'max_gap_s', 'meet_ways_only', 'meet_timebox', 'meet_refill',
                'meet_window', 'meet_copresence', 'release_on_arrival', 'keep_target', 'free_local',
                'auction_min_gap_s', 'free_explore_s', 'meet_near']
INT_PARAMS = {'consumed_confirm_plans', 'unreachable_k'}
FLOAT_PARAMS = {'air_band_top_m', 'unreachable_no_path_s', 'unreachable_margin_m', 'unreachable_block_s', 'max_gap_s',
                'auction_min_gap_s', 'free_explore_s'}
PLATFORM = {'robot1': 'scout', 'robot2': 'anymal_c', 'robot3': 'drone'}


def read_known(path):
    out = []
    with open(path, 'rb') as f:
        while True:
            h = f.read(12)
            if len(h) < 12:
                break
            stamp, n = struct.unpack('<dI', h)
            pts = np.frombuffer(f.read(16 * n), dtype='<f4').reshape(n, 4).copy()
            out.append((stamp, pts))
    return out


def jsonl(path):
    """The lines that parse (a line cut by the end of a run, or with a bare nan, is skipped)."""
    out = []
    with open(path) as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def run_env(run):
    env = {}
    path = os.path.join(run, 'scene_profile_env.txt')
    if os.path.isfile(path):
        for line in open(path):
            if '=' in line:
                k, v = line.rstrip('\n').split('=', 1)
                env[k.replace('export ', '').strip()] = v.strip().strip('"\'')
    return env


def env_params(env):
    """The coop_node parameters that skid_robot.launch sets from the profile and the start line does not record."""
    on = lambda k: env.get(k, 'off') == 'on'  # noqa: E731
    p = {'meet_mate_proximity_m': float(env.get('SKID_MEET_MATE_PROXIMITY_M', '0')),
         'intra_natural': on('SKID_INTRA_NATURAL')}
    if on('SKID_COOP_FIRST_AUCTION_WHOLE_TEAM'):
        p['first_auction_whole_team'] = True
    if on('SKID_MEET_MATE_REGISTER'):
        p['meet_mate_register'] = True
        p['meet_mate_register_timeout_s'] = float(env.get('SKID_MEET_MATE_REGISTER_TIMEOUT_S', '60'))
        at = env.get('SKID_MEET_MATE_REGISTER_AT', 'closest')
        if at != 'closest':
            p['meet_mate_register_at'] = at
            p['meet_mate_register_m'] = float(env.get('SKID_MEET_MATE_REGISTER_M', '5'))
            p['meet_mate_register_dbm'] = float(env.get('SKID_MEET_MATE_REGISTER_DBM', '-40'))
            p['meet_mate_register_max_wait_s'] = float(env.get('SKID_MEET_MATE_REGISTER_MAX_WAIT_S', '120'))
    return p


def node_params(run, robot, extra=None):
    """coop_node's parameters for this robot as the run's start line recorded them (+ extra)."""
    start = next(e for e in jsonl(os.path.join(run, 'coop_cbba_%s.jsonl' % robot)) if e['event'] == 'start')['data']
    p = {'platform': start['platform'], 'enabled': bool(start.get('enabled', True))}
    for k in START_PARAMS:
        if k not in start:
            continue
        v = start[k]
        if k in INT_PARAMS:
            v = int(v)
        elif k in FLOAT_PARAMS:
            v = float(v)
        p[k] = v
    p.update(env_params(run_env(run)))
    p.update(extra or {})
    return p


class Robot(object):
    def __init__(self, run, name, mates):
        self.name, self.mates = name, mates
        self.known = read_known(os.path.join(run, 'coop_known_%s.bin' % name))
        cbba = jsonl(os.path.join(run, 'coop_cbba_%s.jsonl' % name))
        self.track = [(e['stamp_s'], e['data']['x'], e['data']['y'], int(e['data']['hold']), int(e['data']['guided']))
                      for e in cbba if e['event'] == 'state']
        self.track_t = [s[0] for s in self.track]
        self.map_state = [e['stamp_s'] for e in cbba if e['event'] == 'meeting_map_state']
        view = jsonl(os.path.join(run, 'coop_view_%s.jsonl' % name))
        self.joins = [(e['stamp_s'], e['mate'], np.array(e['own_from_mate'], float))
                      for e in view if e['event'] == 'mate_joined']
        self.speeds = [(e['stamp_s'], e['speed']) for e in jsonl(os.path.join(run, 'coop_status_%s.jsonl' % name))
                       if e.get('event') == 'state' and 'speed' in e]

    def pos(self, t):
        """x, y, hold, guided of the last state line at or before t (the node logs them once a second)."""
        i = bisect.bisect_right(self.track_t, t) - 1
        if i < 0:
            return None
        if i + 1 < len(self.track):  # linear between two lines, so the odometry moves smoothly
            a, b = self.track[i], self.track[i + 1]
            w = (t - a[0]) / max(1e-9, b[0] - a[0])
            return (a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3], a[4])
        return self.track[i][1:]

    def speed(self, t):
        v = [s for st, s in self.speeds if st <= t]
        return float(v[-1]) if v else 0.5


def build(run, robots, t0, t1):
    """[(t_ns, [msg, ...])]: the input slots in [t0, t1] and their messages, every robot of the team."""
    R = {r: Robot(run, r, [m for m in robots if m != r]) for r in robots}
    views = {r: C.CoopView(r, R[r].mates) for r in robots}
    # merges: per robot, the joins grouped by stamp; the merge state reaches coop_node at the recorded
    # meeting_map_state nearest before the join (or 0.3 s before it), coop_view applies it at its next 0.5 s tick
    merges = {}
    for r in robots:
        by = {}
        for s, mate, T in R[r].joins:
            by.setdefault(s, []).append((mate, T))
        ms = []
        for s in sorted(by):
            before = [m for m in R[r].map_state if m <= s]
            ms.append((before[-1] if before else s - 0.3, s, by[s]))
        merges[r] = ms
        for at, s, _ in ms:
            if at < t0:
                raise ValueError('%s joins at %.1f, before the window start %.1f' % (r, s, t0))

    def slot(k):
        return int(round(t0 * NS)) + k * TICK_NS + INPUT_OFF_NS

    steps = []
    t0_ns = int(round(t0 * NS))
    n = int((t1 - t0) * NS) // TICK_NS
    # before the window: each robot's own cells as one message at the first slot; the teammates' messages go to the
    # views (not joined yet: kept as the backlog)
    known_i = {r: 0 for r in robots}
    first = []
    for r in robots:
        pts = []
        while known_i[r] < len(R[r].known) and R[r].known[known_i[r]][0] <= t0:
            s, p = R[r].known[known_i[r]]
            pts.append(p)
            for x in robots:
                if x != r:
                    views[x].on_mate_known(r, p, '%s/map' % r, s)
            known_i[r] += 1
        if pts:
            first.append(('known', r, np.concatenate(pts)))
    accepted = {r: 0 for r in robots}
    aligned = {r: {} for r in robots}
    merge_i = {r: 0 for r in robots}
    last_hold = {r: None for r in robots}
    last_view_tick = t0
    last_self = {r: -1e9 for r in robots}
    prev = t0
    for k in range(n):
        t_ns = slot(k)
        t = t_ns / NS
        msgs = list(first) if k == 0 else []
        for r in robots:
            p = R[r].pos(t)
            if p is None:
                continue
            x, y, hold, guided = p
            if last_hold[r] != (hold, guided):
                msgs.append(('bool', r, 'rf_arrival_hold', bool(hold)))
                msgs.append(('bool', r, 'rssi_guidance_active', bool(guided)))
                last_hold[r] = (hold, guided)
            msgs.append(('odom', r, (x, y, 0.0)))
            if t - last_self[r] >= 1.0:
                last_self[r] = t
                v = R[r].speed(t)
                msgs.append(('self', r, v))
                for x_ in robots:  # the teammate's own pose over the link (coop_self), and coop_view's MatePose
                    if x_ == r:
                        continue
                    msgs.append(('mate_self', x_, r, (x, y, 0.0)))
                    for o in views[x_].on_mate_self(r, '%s/map' % r, (x, y, 0.0), v, t):
                        msgs.append(('mate', x_, o.own_frame, o.mate_frame, o.position, o.speed))
        for r in robots:
            while merge_i[r] < len(merges[r]) and merges[r][merge_i[r]][0] <= t:
                _, _, joins = merges[r][merge_i[r]]
                for mate, T in joins:
                    aligned[r][mate] = T
                accepted[r] += 1
                names = [r] + sorted(aligned[r])
                Ts = [np.eye(4)] + [aligned[r][m] for m in sorted(aligned[r])]
                views[r].on_merge(names, Ts, ['%s/map' % m for m in names])
                msgs.append(('merge', r, names, Ts, accepted[r]))
                merge_i[r] += 1
        for r in robots:
            while known_i[r] < len(R[r].known) and R[r].known[known_i[r]][0] <= t:
                s, p = R[r].known[known_i[r]]
                msgs.append(('known', r, p))
                for x_ in robots:
                    if x_ != r:
                        for o in views[x_].on_mate_known(r, p, '%s/map' % r, t):
                            msgs.append(('team_known', x_, o.frame, o.points))
                known_i[r] += 1
        # coop_view's 0.5 s timer
        if int(t * 2) != int(prev * 2) or k == 0:
            for r in robots:
                for o in views[r].tick(t):
                    if isinstance(o, C.MateFrame):
                        msgs.append(('mate_frame', r, o.mate_frame, o.own_frame, o.T))
                    elif isinstance(o, C.TeamKnown):
                        msgs.append(('team_known', r, o.frame, o.points))
        prev = t
        steps.append((t_ns, msgs))
    return t0_ns, steps


def tick_slot(t_ns):
    """The tick slot before an input slot."""
    return t_ns - INPUT_OFF_NS + TICK_OFF_NS


def summary(steps):
    kinds = {}
    for _, msgs in steps:
        for m in msgs:
            kinds[m[0]] = kinds.get(m[0], 0) + 1
    return kinds


if __name__ == '__main__':
    t0_ns, steps = build(sys.argv[1], ['robot1', 'robot2', 'robot3'], float(sys.argv[2]), float(sys.argv[3]))
    print(len(steps), summary(steps))
