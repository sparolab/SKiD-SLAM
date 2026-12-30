"""The drone's two switches in a run, beside the 14 lines. SKID_AERIAL_EARLY_BRAKING: does the simulated drone follow as late as the switch assumes,
does it stop less often for being too far off its path, does it end its path at the goal? SKID_AERIAL_ESCAPE_BY_TIME: does a drone whose start is
blocked try to leave once per second, and say "stuck" after 10 s of refusals? Contacts are line 10. The limits were set before the first run with the
switches. A situation that never came up is 'not shown'. Needs SKID_AERIAL_COMMAND_LOG=on."""
import math
import re

import numpy as np

import lag as lagfit
from records import Missing, row, tried
from truth import Truth

LAG, LAG_AND_DELAY, REMAINING = (.47, .93), (.70, 1.00), .08     # s, s, m/s: the drone the switch was made for
SPEED, ACCELERATION = .6, .8                                     # m/s, m/s2: the tracker's limits
STOPS_PER_MINUTE = 1.75
PAST_GOAL = .16                                                  # m, the median
NEEDED = 10                                                      # brakings, ends of a path
BRAKING, STUCK, RECORDS = 'drone, early braking', 'drone, blocked start', 'drone, records'


class Records:
    def __init__(self, run):
        self.run, self.r = run, next(r for r in run.robots if run.platform[r] == 'drone')
        name = lambda f: f % self.r
        self.events = run.jl(name('%s_aerial_events.jsonl'), must=True)
        self.sent = run.jl('drone_command_sent.jsonl', must=True)
        log = run.jl(name('%s_aerial_commands.jsonl'), must=True)
        self.points = [e for e in log if e['k'] == 'setpoint']
        self.commands = [e for e in log if e['k'] == 'command']
        if not self.events or not self.sent or not self.points or not self.commands:
            raise Missing('events or commands of the drone')
        self.waypoints, self.radio = run.jl(name('%s_gbplanner_waypoints.jsonl'), must=True), run.jl(name('%s_rssi_inlet.jsonl'), must=True)
        self.coop = run.jl(name('coop_cbba_%s.jsonl'), must=True)
        self.end = self.events[-1]['stamp']
        self.stops = [e['stamp'] for e in self.events if e['event'] == 'replan_required' and e['reason'] == 'tracking_error_replan']
        self.t = np.array([e['t'] for e in self.points])
        self.place, self.speed = np.array([e['p'] for e in self.points]), np.linalg.norm([e['v'] for e in self.points], axis=1)
        own = np.loadtxt(run.need(name('state_%s.csv')), delimiter=',', skiprows=1)
        self.own_t, self.own, self.own_q = own[:, 0] / 1e9, own[:, 1:4], own[:, 4:8]      # the LiDAR's place in the drone's map


def flights(rec):
    """[(start, end)] of every path flown: from its activation to the first set-point at rest. A flight can end without an event, but after every end
    the set-point has velocity and acceleration exactly zero."""
    rest = np.array([not any(e['v']) and not any(e['a']) for e in rec.points])
    out, start, end, planned = [], None, None, None

    def close(x):
        x = x if end is None else min(x, end)
        i, j = np.searchsorted(rec.t, [start, x])
        moving = np.flatnonzero(~rest[i:j])          # the first set-point of a path from rest is at rest too
        if not len(moving):
            x = start
        else:
            stopped = np.flatnonzero(rest[i + moving[0]:j])
            x = min(x, rec.t[i + moving[0] + stopped[0]]) if len(stopped) else x
        out.append((start, max(x, start)))
    for e in rec.events + [dict(stamp=rec.end, event='end', reason='')]:
        kind = e['event']
        if start is not None and kind in ('replan_required', 'arrival', 'trajectory_activated', 'end'):
            close(e['stamp'])
            start = end = None
        duration = re.search(r'duration=([\d.e\-]+)', e['reason']) if kind in ('trajectory_command_started', 'retarget_planned') else None
        if kind == 'trajectory_activated':
            start = e['stamp']
        elif kind == 'trajectory_command_started' and start is not None:
            end = start + float(duration[1]) if duration else None
        elif kind == 'retarget_planned':
            planned = float(duration[1]) if duration else None
        elif kind == 'trajectory_retargeted' and start is not None:
            end = e['stamp'] + planned if planned else None
    return out


def brakings(rec):
    """[(command, true velocity)] in the axes of the drone's map, 50 Hz; and how many were left out: a stop, a hold or an old command inside"""
    pose = dict(line.strip().split('=', 1) for line in rec.run.text('start_poses.env').split('\n') if '=' in line)
    yaw = float(pose['SKID_R%s_YAW' % rec.r[5:]])
    truth, c, s = Truth(rec.run), math.cos(yaw), math.sin(yaw)
    v = truth.velocity(rec.r)
    v = np.stack([c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1], v[:, 2]], -1)
    t = np.array([e['t'] for e in rec.sent])
    command = np.array([e.get('sent', e['c'][:3]) for e in rec.sent])
    good = np.array([e['phase'] == 'fly' and e.get('fresh', False) and e.get('tracking', False) for e in rec.sent])
    out, left = [], 0
    for a, b in lagfit.windows(rec.t, rec.speed):
        u = np.arange(a, b, lagfit.STEP)
        k = np.searchsorted(t, u, 'right') - 1
        n = np.clip(np.searchsorted(truth.t, u), 1, len(truth.t) - 1)
        known = np.minimum(abs(u - truth.t[n]), abs(u - truth.t[n - 1])).max() < .1      # false in a gap of truth.bin
        if k[0] < 0 or not known or b > min(t[-1], truth.t[-1]) or not good[k].all() or (u - t[k]).max() > .1 or any(a <= x <= b for x in rec.stops):
            left += 1
            continue
        out.append((command[k], np.stack([np.interp(u, truth.t, v[:, i]) for i in range(3)], -1)))
    return out, left


def past_goal(rec):
    """[(m past the last point of a path, along its last part, time)], the body's own pose"""
    q, out, fast = rec.own_q.T, [], None
    up = np.stack([2 * (q[0] * q[2] + q[1] * q[3]), 2 * (q[1] * q[2] - q[0] * q[3]), 1 - 2 * (q[0] ** 2 + q[1] ** 2)], -1)
    body = rec.own - rec.run.mount[rec.r][2] * up
    for i, v in enumerate(rec.speed):
        if v >= .3:
            fast = i
        elif fast is not None and (v <= .02 or any(abs(rec.t[i] - x) < .15 for x in rec.stops)):
            fast, goal = None, rec.place[i]
            way = goal - rec.place[max(0, i - 75)]
            if np.linalg.norm(way) < .1 or rec.speed[max(0, i - 3)] > .15:
                continue                             # stopped on the way: no end of a path
            again = np.flatnonzero((rec.t > rec.t[i] + .1) & (rec.speed > .05))[:1]
            w = (rec.own_t >= rec.t[i] - .5) & (rec.own_t <= rec.t[i] + 3) & (rec.own_t <= (rec.t[again[0]] if len(again) else 1e9))
            if w.any():
                out.append((float(((body[w] - goal) @ (way / np.linalg.norm(way))).max()), rec.t[i]))
    return out


def early_braking(rec):
    if rec.run.env.get('SKID_AERIAL_EARLY_BRAKING') != 'on':
        return [row(BRAKING, 'not shown', note='SKID_AERIAL_EARLY_BRAKING was off')]
    told = rec.run.jl('%s_early_braking.jsonl' % rec.r, must=True)
    rows = []
    if not told or told[0].get('event') != 'early_braking_on':
        rows.append(row(BRAKING, 'no', note='the program did not say that early braking is on'))
    try:
        (W, left), why = brakings(rec), ''
    except Missing as e:      # the other numbers do not need it
        W, left, why = [], 0, '; %s' % e
    ok, first = False, len(rows) + 1
    if len(W) < NEEDED:
        rows.append(row(BRAKING, 'not shown', '%d usable brakings, %d left out' % (len(W), left), '%d' % NEEDED, 'the lag; without it the next numbers are printed, not judged' + why))
    else:
        (lag, late, error), a, b, c = lagfit.fit(W)
        within = lambda x, limits: limits[0] - 1e-9 <= round(x, 2) <= limits[1] + 1e-9
        ok = error <= REMAINING and all(within(x, LAG) for x in (lag, *a)) and all(within(x, LAG_AND_DELAY) for x in (lag + late, *c))
        rows.append(row(BRAKING, 'yes' if ok else 'no', 'lag %.2f s (90 %% %.2f-%.2f), delay %.2f (%.2f-%.2f), sum %.2f (%.2f-%.2f), remaining error %.3f m/s, %d brakings, %d left out' % (lag, *a, late, *b, lag + late, *c, error, len(W), left),
                        'lag %.2f-%.2f, sum %.2f-%.2f s, error %.2f m/s' % (LAG + LAG_AND_DELAY + (REMAINING,)), 'is it the drone the switch was made for' + ('' if ok else ': no, so the next numbers are printed, not judged')))
    F = [e for e in rec.sent if e['phase'] == 'fly' and 'sent' in e]
    if len(F) > 1:
        v, t = np.array([e['sent'] for e in F]), np.array([e['t'] for e in F])
        n, d = np.linalg.norm(v, axis=1), np.linalg.norm(np.diff(v, axis=0), axis=1)
        old = (n[1:] == 0) & np.array([not e.get('fresh', True) for e in F[1:]])               # to zero at once when the data is old
        over = (d > ACCELERATION * np.maximum(np.diff(t), .001) + 1e-4) & ~old                 # the log keeps 1e-5 m/s
        rows.append(row(BRAKING, 'yes' if n.max() <= SPEED + 2e-5 and not over.any() else 'no', 'largest %.4f m/s, %d of %d changes too fast, %d steps to zero for old data' % (n.max(), over.sum(), len(d), old.sum()), '%g m/s, %g m/s2' % (SPEED, ACCELERATION), 'the commands sent'))
    paths = flights(rec)
    seconds = sum(b - a for a, b in paths)
    rate = len(rec.stops) / max(seconds / 60, 1e-9)
    rows.append(row(BRAKING, 'not shown' if not seconds else 'yes' if rate <= STOPS_PER_MINUTE else 'no', '%.2f per minute: %d in %.0f s of flight on %d paths' % (rate, len(rec.stops), seconds, len(paths)), '%g' % STOPS_PER_MINUTE, 'stops for being more than 0.25 m off the path'))
    past = past_goal(rec)
    if len(past) < NEEDED:
        rows.append(row(BRAKING, 'not shown', '%d ends of a path' % len(past), '%d' % NEEDED, 'way past the goal'))
    else:
        m = np.array([x for x, _ in past])
        rows.append(row(BRAKING, 'yes' if np.median(m) <= PAST_GOAL else 'no', 'median %.2f m of %d, largest %.2f m at %.0f s' % (np.median(m), len(m), m.max(), past[int(m.argmax())][1]), 'median %g m' % PAST_GOAL, 'way past the goal'))
    return rows if ok else rows[:first] + [dict(x, answer='') for x in rows[first:]]


def blocked_starts(rec):
    """[(first, last refusal)] of every time the start was refused for 1 s or more; refusals up to 11 s apart belong together. With SKID_DRONE_NEARBY_GROUND=on
    a start that is refused for its height only is none of them: nothing is in the body volume, and the drone climbs or descends instead of leaving a wall"""
    by_height = set()
    if any(e['event'] == 'nearby_ground_on' for e in rec.events):
        by_height = {e['goal_id'] for e in rec.events if e['event'] == 'body_collision_detail' and e['reason'].startswith('local_hits=0;shared_hits=0;unknown=0')}
    at = [e['stamp'] for e in rec.events if e['event'] == 'goal_rejected' and e['reason'].startswith('start_not') and e.get('goal_id') not in by_height]
    at += [e['sim_s'] for e in rec.waypoints if e['event'] == 'start_blocked_body_state']
    at += [e['stamp'] for e in rec.events if e['event'] == 'rim_escape_refused' and not e['reason'].startswith(('not_at_rest', 'body_moved'))]
    out = []
    for x in sorted(at):
        if not out or x - out[-1][1] > 11:
            out.append([x, x])
        out[-1][1] = x
    return [(a, b) for a, b in out if b - a >= 1]


def unsaid(rec, a, b):
    """The first moment in a..b from which the drone rested 10 s, blocked, without an escape and without saying "stuck", or None. 1.5 s are left for the clocks"""
    held = [e['sim_s'] for e in rec.radio if e.get('arrival_mode', 0) == 1]
    flown = [e['stamp'] for e in rec.events if e['event'] == 'trajectory_activated']
    said = [(e['stamp'], e['event'] == 'stuck') for e in rec.events if e['event'] in ('stuck', 'stuck_end')]
    x = a
    while x + 11.5 <= min(b + 1.5, rec.end):
        p = rec.own[(rec.own_t >= x) & (rec.own_t <= x + 10)]
        rests = len(p) and np.linalg.norm(p - p[0], axis=1).max() < .25
        before = [v for t, v in said if t <= x]
        stuck = any(v for t, v in said if x <= t <= x + 11.5) or (before and before[-1])
        if rests and not stuck and not any(x < t <= x + 10 for t in flown) and not any(x <= t <= x + 11.5 for t in held):
            return x
        x += .5
    return None


def blocked(rec):
    if rec.run.env.get('SKID_AERIAL_ESCAPE_BY_TIME') != 'on':
        return [row(STUCK, 'not shown', note='SKID_AERIAL_ESCAPE_BY_TIME was off')]
    rows, B = [], blocked_starts(rec)
    if not any(e['event'] == 'escape_by_time_on' for e in rec.events):
        rows.append(row(STUCK, 'no', note='the flight node did not say that escape by time is on'))
    if not B:
        rows.append(row(STUCK, 'not shown', note='no start was blocked for 1 s or more'))
    tries = [e['stamp'] for e in rec.events if e['event'] in ('rim_escape_attempt', 'rim_escape_refused', 'rim_escape_started')]
    for a, b in B:
        first = min([x - a for x in tries if x >= a - .3] or [math.inf])
        then = next(('%s at %.1f s' % (e['event'], e['stamp']) for e in rec.events if e['event'] in ('stuck', 'rim_escape_done') and e['stamp'] >= a - .3), 'no escape and no "stuck"')
        rows.append(row(STUCK, 'yes' if first <= 1.2 else 'no', 'first attempt %s, then %s' % ('never' if first == math.inf else 'after %.1f s' % first, then), '1.2 s', 'start blocked %.1f to %.1f s' % (a, b)))
        x = unsaid(rec, a, b)
        if x is not None:
            rows.append(row(STUCK, 'no', 'at rest and blocked from %.1f s' % x, '10 s', 'no escape flown and no "stuck" said; %d attempts in these 10 s' % sum(x <= t <= x + 10 for t in tries)))
    said = [e for e in rec.events if e['event'] in ('stuck', 'stuck_end')]
    states = [(e['stamp_s'], e['data'].get('key')) for e in rec.coop if e['event'] == 'state' and e['data'].get('key')]
    for i, e in enumerate(said):
        if e['event'] != 'stuck':
            continue
        t, until = e['stamp'], said[i + 1]['stamp'] if i + 1 < len(said) else rec.end
        back = sum(x['event'] == 'region_end' and x['data'].get('why') == 'stuck' and t - 1 <= x['stamp_s'] <= t + 3 for x in rec.coop)
        held = sum(t + 3 < s < until for s, _ in states)
        before = [s for s, _ in states if s < t]
        had = bool(before) and before[-1] > t - 2
        rows.append(row(STUCK, 'yes' if back == int(had) and not held else 'no', 'given back %d times, a region held for %d s meanwhile' % (back, held), 'once, 0 s', 'stuck at %.1f s, %s a region: %s' % (t, 'with' if had else 'without', e['reason'][:120])))
    if not any(e['event'] == 'stuck' for e in said):
        rows.append(row(STUCK, 'not shown', note='the drone never said "stuck"; giving a region back is not shown'))
    return rows


def drone_report(run, options):
    if run.env.get('SKID_AERIAL_COMMAND_LOG') != 'on':
        return [row(RECORDS, 'not shown', note='SKID_AERIAL_COMMAND_LOG was off: the drone\'s commands were not recorded')]
    rec = Records(run)
    rate = [len(x) / max(x[-1]['t'] - x[0]['t'], 1e-9) for x in (rec.points, rec.commands)]
    whole = min(rate) > 45 and rec.t[-1] > rec.end - 5
    return tried(BRAKING, early_braking, rec) + tried(STUCK, blocked, rec) + [row(RECORDS, 'yes' if whole else 'no', '%.0f set-points and %.0f commands per second, until %.0f of %.0f s' % (*rate, rec.t[-1], rec.end), 'above 45 per second, to the end')]
