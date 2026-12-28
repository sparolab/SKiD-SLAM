"""Lines 12 and 13: robots that stand, from the ground truth pose (2 Hz), from the robot's first auction to the end of the run.

Standing: every second that lies in some 10 s in which the robot never was more than 0.25 m (xy) from its place at the start of these 10 s. A
stop of 10 s or more counts whole, a shorter one not at all, and it does not matter how often the pose is sampled or how much a standing robot shakes.
A real turn is not standing: such 10 s do not count while the robot turns by at least 90 deg net, in one direction, from their start to their end.
That exemption ends once the robot has turned more than 360 deg in sum since it came to that place; every second after that counts.
Counted for line 12: a standing second in which the robot holds a region, or in which the drone's flight layer refused its start or its target
within the last 6 s, region or not. No second counts twice. Not counted: the written waits (the hold at the anchor, the wait phases of the radio stage)."""
import bisect
import math

from records import TAIL_S, Missing, distance, each_robot, row, tried, whole

LIMIT_S = 20
STAND_M, STAND_S, TURN_DEG, TURNED_DEG, REFUSED_S = .25, 10, 90, 360, 6
REFUSALS = ('backend_goal_rejected', 'goal_not_flown', 'start_blocked_body_state')


class Last:
    """the last value not later than t, no older than `age` seconds"""

    def __init__(self, rows, age):
        rows = sorted(rows, key=lambda r: r[0])
        self.t, self.v, self.age = [r[0] for r in rows], [r[1] for r in rows], age

    def __call__(self, t):
        i = bisect.bisect_right(self.t, t + 1e-6) - 1
        return self.v[i] if i >= 0 and t - self.t[i] <= self.age else None


def seconds(t, p, first, last, yaw=None):
    """the whole seconds first..last in which the robot stands. t: times, p: places, yaw: heading in deg (None: turns are not exempted)"""
    out, heading, turned = set(), [0.], [0.]      # heading without jumps, and the sum of all turning
    if yaw is not None:
        for u, v in zip(yaw, yaw[1:]):
            d = (v - u + 180) % 360 - 180
            heading.append(heading[-1] + d)
            turned.append(turned[-1] + abs(d))
    for i, u in enumerate(t):
        j = bisect.bisect_right(t, u + STAND_S + 1e-6) - 1
        if j <= i or t[j] - u < STAND_S - 1 or any(distance(p[i], q) > STAND_M for q in p[i + 1:j + 1]):
            continue
        x = range(math.ceil(u), int(t[j]) + 1)
        if yaw is not None and abs(heading[j] - heading[i]) >= TURN_DEG:
            k = i                                 # since when it is at this place
            while k > 0 and distance(p[k - 1], p[i]) <= STAND_M:
                k -= 1
            x = [v for v in x if turned[min(bisect.bisect_right(t, v + 1e-6) - 1, j)] - turned[k] > TURNED_DEG]
        out.update(x)
    return {x for x in out if first <= x <= last}


def spans(x):
    """'120-140 s, ...', the longest first"""
    s = []
    for v in sorted(x):
        if s and v - s[-1][1] <= 1:
            s[-1][1] = v
        else:
            s.append([v, v])
    return ', '.join('%d-%d s' % (a, b) for a, b in sorted(s, key=lambda q: q[0] - q[1])[:6]) or 'none'


def standing(run, r):
    """The standing seconds of one robot: region, refused (without a region), neither, waits; no_exemption: the number with turns counted;
    gap: what is not in the records, so that few standing seconds are no yes; last: the last second looked at; refusals: times"""
    t, p = run.track(r)
    t, place, yaw = list(t), [tuple(q[:2]) for q in p], list(p[:, 5])
    E = run.jl('coop_cbba_%s.jsonl' % r, must=True)
    t0 = next((e['stamp_s'] for e in E if e['event'] == 'round'), None)
    if t0 is None:
        return None
    if len(t) < 20:
        raise Missing('ground truth of %s' % r)
    region = Last([(e['stamp_s'], e['data'].get('key') or '') for e in E if e['event'] == 'state'], 2.5)
    radio = [e for e in run.jl('%s_rssi_inlet.jsonl' % r, must=True) if e['event'] == 'state']
    if not radio:
        raise Missing('the state lines in %s_rssi_inlet.jsonl' % r)
    waits = Last([(e['sim_s'], e.get('arrival_mode', 0) == 1 or e.get('wait_phase') in ('group', 'dwell') or e.get('whole_team_phase') == 'holding') for e in radio], 3)
    refusals = [e['sim_s'] for e in run.jl('%s_gbplanner_waypoints.jsonl' % r) if e['event'] in REFUSALS]
    refused = Last([(s, 1) for s in refusals], REFUSED_S)
    first, last = math.ceil(t0), int(t[-1])
    S, every = seconds(t, place, first, last, yaw), seconds(t, place, first, last)
    W = {x for x in S if waits(x)}
    S -= W
    H = {x for x in S if region(x)}
    F = {x for x in S if refused(x)} - H
    gap = [] if whole(run, dict(length_s=0), r) else ['ground truth of %s after %.0f s' % (r, t[-1])]
    gap += ['the planner log of %s' % r] if not run.has('%s_gbplanner_waypoints.jsonl' % r) else []
    gap += ['the logs of %s after %.0f s' % (r, x) for x in [min(E[-1]['stamp_s'], radio[-1]['sim_s'])] if x < run.end - TAIL_S]
    return dict(gap='missing: ' + ', '.join(gap) if gap else '', region=H, refused=F, neither=S - H - F, waits=W, last=last, refusals=refusals, t0=t0,
                no_exemption=sum(1 for x in every if not waits(x) and (region(x) or refused(x))))


def judge(run, options):
    def one(r):
        s, name = standing(run, r), run.name[r]
        if s is None:
            return [row(12, 'not shown', '%s: no auction' % name, '%d s' % LIMIT_S), row(13, 'by hand', '%s: no auction' % name)]
        both = s['region'] | s['refused']
        n = len(both)
        note = 'with a region %d, refused without one %d (%s)' % (len(s['region']), len(s['refused']), spans(both))
        if n < LIMIT_S <= s['no_exemption']:
            note += '; met only because real turns do not count: %d s with them' % s['no_exemption']
        answer = 'no' if n >= LIMIT_S else 'yes' if whole(run, options) and not s['gap'] else 'not shown'
        return [row(12, answer, '%s: %d s' % (name, n), '%d s' % LIMIT_S, note + ('; ' + s['gap'] if s['gap'] else '')),
                row(13, 'by hand', '%s: %s' % (name, at_the_end(s)), '', 'standing without a region and without a refusal %d s in all (%s); %d refused goals in the run' % (
                    len(s['neither']), spans(s['neither']), len(s['refusals'])))]
    return each_robot(run, (12, 13), one) + tried(13, sent_home, run)


def sent_home(run):
    return [row(13, 'no', 'a planner sent its robot home', '', 'HOMING ENGAGED in launch.log')] if 'HOMING ENGAGED' in run.text('launch.log') else []


def at_the_end(s):
    S, x = s['region'] | s['refused'] | s['neither'] | s['waits'], s['last']
    if x not in S:
        return 'moves at the end'
    while x - 1 in S:
        x -= 1
    late = set(range(x, s['last'] + 1))
    kinds = ', '.join('%s %d s' % (k, len(late & s[v])) for k, v in (('with a region', 'region'), ('refused', 'refused'), ('without either', 'neither'), ('in a written wait', 'waits')) if late & s[v])
    return 'STANDS at the end, since %d s: %s; %d refused goals in that time' % (x, kinds, sum(t >= x for t in s['refusals']))
