"""What lines 7 and 8 need beside common/health.py: lost samples, who read the ground truth, the distance from the floor, the delay of the stack."""
import json
import math
import re

import numpy as np

from contact import solid
from records import Missing, each_robot, row, whole

OFF_FLOOR = 1.0   # m
DELAY = .5        # s simulated


def _reports(run):
    """the delays in launch.log, one every 10 s of real time. This simulator never runs faster than real time, so fewer mean a cut log"""
    lag = [float(x) for x in re.findall(r'largest delay behind the simulator ([0-9.]+) s', run.text('launch.log'))][1:]   # the first one covers the start
    return lag, 10 * len(lag) >= run.end - run.start - 30


def _answer(run, options, bad, record_whole, record):
    if not bad and not record_whole:
        raise Missing('a part of ' + record)
    return 'no' if bad else 'yes' if whole(run, options) else 'not shown'


def samples(run, options):
    """Line 7: no sample of the simulator was lost"""
    log = run.text('launch.log')
    lost = [w for w in ('DATA LOST', 'SIMULATOR GONE') if w in log]
    return [row(7, _answer(run, options, lost, _reports(run)[1], 'launch.log'), ', '.join(lost) or 'none', '', 'lost simulator samples')]


def readers(run, options):
    """Line 7: only the allowed programs read the ground truth; looked at every 10 s of the run"""
    looks = run.jl('truth_subscribers.jsonl', must=True)
    if not looks:
        raise Missing('truth_subscribers.jsonl')
    wrong = sorted({name for look in looks for _, name, why in look['readers'] if not why})
    bad = sum(not look['ok'] for look in looks)
    looked = looks[-1]['wall_s'] - looks[0]['wall_s'] >= run.end - run.start - 30      # real time against simulated time: never faster
    return [row(7, _answer(run, options, bad, looked, 'truth_subscribers.jsonl'), '%d looks, %d with a wrong reader or publisher' % (len(looks), bad), '', 'readers of the ground truth' + (': ' + ', '.join(wrong) if wrong else ''))]


def off_floor(p, bounds, boxes):
    """m from the floor: beyond the bounds of the map, or into a box (to its nearest side)"""
    x0, y0, x1, y1 = bounds
    d = math.hypot(max(x0 - p[0], 0, p[0] - x1), max(y0 - p[1], 0, p[1] - y1))
    for b in boxes:
        a, dx, dy = math.radians(b['yaw_deg']), p[0] - b['center'][0], p[1] - b['center'][1]
        u, v = abs(math.cos(a) * dx + math.sin(a) * dy), abs(-math.sin(a) * dx + math.cos(a) * dy)
        d = max(d, min(b['size'][0] / 2 - u, b['size'][1] / 2 - v))
    return max(d, 0.)


def floor(run, options):
    """Line 7 in the city: no robot is more than 1 m off the floor. In the town a report only. The first 5 s are left out"""
    world = json.load(open(options.get('map') or run.need('map.json')))

    def one(r):
        t, p = run.track(r)
        t, p = t[t >= 5], p[t >= 5]
        if not len(t):
            raise Missing('ground truth of %s after 5 s' % r)
        d = np.array([off_floor(q, world['bounds'], () if run.platform[r] == 'drone' else solid(world['boxes'])) for q in p])
        answer = 'no' if d.max() > OFF_FLOOR else 'yes' if whole(run, options, r) else 'not shown'
        return [row(7, answer if run.scene == 'city' else '', 'at most %.2f m at %.0f s' % (d.max(), t[d.argmax()]), '%g m' % OFF_FLOOR, '%s off the floor' % run.name[r])]
    return each_robot(run, 7, one)


def delay(run, options):
    """Line 8. Whether a delay was caused from outside, a person decides: then the run neither passes nor fails"""
    lag, log_whole = _reports(run)
    if not lag:
        raise Missing('the delay in launch.log')
    return [row(8, _answer(run, options, max(lag) >= DELAY, log_whole, 'launch.log'), 'largest %.3f s, %d of %d reports at the limit or above' % (max(lag), sum(x >= DELAY for x in lag), len(lag)), 'below %g s simulated' % DELAY)]


def overlaps(run, options):
    """A report: robots pass through each other in this simulator"""
    if not run.has('robot_distances.json'):
        return [row('robots', '', '', '', 'robot_distances.json is not there: overlaps are not known')]
    return [row('robots', '', 'smallest gap %.2f m at %.1f s, overlap %.1f s' % (p['min_gap_m'], p['min_gap_t_ns'] * 1e-9, p['overlap_time_s']), '', '%s-%s' % (p['a'], p['b'])) for p in json.load(open(run.path_to('robot_distances.json')))['pairs']]


def near_points(run, options):
    """A report: does the drone's LiDAR see the drone itself?"""
    counts = re.findall(r'drone LiDAR points nearer than 0.75 m in the air so far: (\d+)', run.text('launch.log'))
    if not counts:
        raise Missing('the count of near LiDAR points in launch.log')
    return [row('drone, sees itself', '', '%s LiDAR points nearer than 0.75 m in the air' % counts[-1], '', 'to be looked at by hand when it is not 0: a wall very near gives the same picture')]
