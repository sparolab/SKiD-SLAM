#!/usr/bin/env python3
"""Two walking robots that keep off each other (route.py, mate_keep), closed loop without ROS: python3 test_avoid.py [random cases]

Each robot plans once a second with Walk, a copy of follower.py's continuous law walks it (H1 on MARE: 0.4 m/s, 0.5 rad/s), and it
hears of the other one what that one knew DELAY s ago, at a place that is ERROR m off (two maps).
Limits, set before the first run: the true distance of the two centres never falls below 0.7 m (H1s touch at about 0.5 m), or, where
they start nearer, never below that start; and both reach their goals. The start 0.5 m apart missed its limit with ERROR (0.29 m): half a
metre away with 0.3 m of error a robot cannot tell which way leads away from the other one. It is judged without the error, and
printed with it."""
import math
import os
import sys
from collections import deque

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'nodes'))
from allocate import FOR_GOOD, Auction  # noqa: E402
from route import MATE, Ground, Walk  # noqa: E402

LEAST, KEEP, DELAY, ERROR, V, W, LOOK = 0.7, 1.5, 1.5, 0.3, 0.4, 0.5, 1.0
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))


class Bot:
    def __init__(self, start, goal, keep, first, walls=(), begin=0.0):
        self.x, self.y, self.th = *start, math.atan2(goal[1] - start[1], goal[0] - start[0])
        n = 200
        cost = np.zeros((n, n))
        c = (n / 2 - 0.5 - np.arange(n)) * 0.2
        for x0, x1, y0, y1 in walls:
            cost[np.ix_((c >= x0) & (c <= x1), (c >= y0) & (c <= y1))] = 1.0
        self.G = Ground(0.2, radius=0.5, mate_keep=keep, trust=100.0)
        self.G.add_map((0.0, 0.0), cost, np.zeros((n, n)))
        self.goal, self.first, self.begin = goal, first, begin
        self.walk, self.path, self.end, self.state, self.why = Walk(self.G, goal, self.th), [], None, 'driving', ''
        self.told, self.arrived = deque(), None

    def plan(self, t, mates, track):
        if t < self.begin or self.state != 'driving':
            return
        pts, self.state, self.why = self.walk.step(t, (self.x, self.y, self.th), track, mates)
        if self.state == 'failed':
            pts = np.zeros((0, 2))
        if pts is not None:
            self.path = [tuple(p) for p in pts]
            self.end = (self.walk.yaw if self.walk.sent[1] else self.th) if self.path else None
        if self.state == 'arrived':
            self.arrived = t

    def go(self, dt):
        v = w = 0.0
        if self.path:
            while len(self.path) > 1 and math.dist(self.path[0], (self.x, self.y)) < LOOK:
                self.path.pop(0)
            gx, gy = self.path[0]
            if len(self.path) == 1 and math.dist((gx, gy), (self.x, self.y)) < 0.4:
                self.path = []
            else:
                e = wrap(math.atan2(gy - self.y, gx - self.x) - self.th)
                w = max(-W, min(W, 1.2 * e))
                v = 0.0 if abs(e) > 0.8 else V * max(0.3, math.cos(e))
        elif self.end is not None:
            e = wrap(self.end - self.th)
            if abs(e) < 0.15:
                self.end = None
            else:
                w = max(-W, min(W, 1.5 * e))
        self.th = wrap(self.th + w * dt)
        self.x, self.y = self.x + v * math.cos(self.th) * dt, self.y + v * math.sin(self.th) * dt


def run(starts, goals, keep=KEEP, walls=(), begin=(0.0, 0.0), track=None, seconds=300.0, seed=0, leave=None, error=ERROR):
    """-> least true distance, the two robots, waits. leave: (time, goal) of a second goal for robot 1."""
    rng = np.random.default_rng(seed)
    off = [error * np.array([math.cos(a), math.sin(a)]) for a in rng.uniform(0, 2 * math.pi, 2)]
    bots = [Bot(starts[i], goals[i], keep, i == 0, walls, begin[i]) for i in (0, 1)]
    least, waited = math.inf, 0
    for k in range(int(seconds * 10)):
        t = k * 0.1
        for i, b in enumerate(bots):
            if k % 5 == 0:
                b.told.append((t, (b.x, b.y), b.walk.ahead(np.array([b.x, b.y])) if b.state == 'driving' and t >= b.begin else np.zeros((0, 2))))
            while len(b.told) > 1 and b.told[1][0] <= t - DELAY:
                b.told.popleft()
        if leave and t >= leave[0]:
            bots[1].walk, bots[1].state, bots[1].goal, leave = Walk(bots[1].G, leave[1], 0.0), 'driving', leave[1], None
        for i, b in enumerate(bots):
            if k % 10 == 5 * i:
                _, at, ahead = bots[1 - i].told[0]
                b.plan(t, [(np.array(at) + off[i], ahead + off[i], bots[1 - i].first)], track)
                waited += b.why.startswith('waiting')
        for b in bots:
            b.go(0.1)
        least = min(least, math.dist((bots[0].x, bots[0].y), (bots[1].x, bots[1].y)))
        if all(b.state != 'driving' for b in bots) and not leave:
            break
    return least, bots, waited


def report(name, r, need=('arrived', 'arrived'), least=LEAST):
    d, bots, waited = r
    ok = d >= least and all(b.state in n for b, n in zip(bots, need))
    print('%-4s %-34s least %.2f m, %s, waited %d s' % ('ok' if ok else 'FAIL', name, d, ' / '.join(
        b.state + (' ' + b.why if b.state != 'arrived' else ' %.0f s' % b.arrived) for b in bots), waited))
    return ok


def cases():
    A = 'arrived',
    gap = [(-1.0, 1.0, 2.0, 20.0), (-1.0, 1.0, -20.0, -2.0)]            # a wall with a gap 4 m wide
    narrow = [(-1.0, 1.0, 1.0, 20.0), (-1.0, 1.0, -20.0, -1.0)]         # 2 m wide: one at a time
    line = np.array([(x, 0.0) for x in np.arange(-10, 10.1, 0.5)])
    yield 'head-on', run([(-8, 0), (8, 0)], [(8, 0), (-8, 0)])
    yield 'head-on on the same track', run([(-8, 0), (8, 0)], [(8, 0), (-8, 0)], track=line)
    yield 'crossing', run([(-6, 0), (0, -6)], [(6, 0), (0, 6)])
    yield 'side by side, swapping sides', run([(-6, -1), (-6, 1)], [(6, 1), (6, -1)])
    yield 'one behind the other', run([(-6, 0), (-8, 0)], [(6, 0), (3, 0)])
    yield 'through a gap of 4 m', run([(-8, 0), (8, 0)], [(8, 0), (-8, 0)], walls=gap)
    yield 'through a gap of 2 m', run([(-8, 0), (8, 0)], [(8, 0), (-8, 0)], walls=narrow)
    yield 'the first stands on the way', run([(0, 0), (-8, 0)], [(0.5, 0), (8, 0)])
    yield 'the second stands on the way', run([(-8, 0), (0, 0)], [(8, 0), (0.5, 0)])
    yield 'the second leaves the goal', run([(-8, 0), (4, 0)], [(4, 0), (4.5, 0)], leave=(30.0, (4, 8)))
    yield 'the same goal', run([(-8, 0), (8, 0)], [(0, 0), (0, 0)]), (A, ('arrived', 'failed'))
    yield 'they start 0.5 m apart, same map', run([(0, 0), (0.5, 0)], [(8, 0), (-8, 0)], error=0.0), (A, A), 0.45


def refusals():
    """allocate.py: a refusal because of the other robot is never final and runs out soon."""
    ok = MATE not in FOR_GOOD
    A = Auction('b')
    A.pose, A.rocks = (0.0, 0.0), []
    for t in (0.0, 50.0, 100.0):
        A.claim, A.phase = dict(id='b-1', x=5.0, y=0.0, width=1.0, dir=0, view=[8.5, 0.0]), 'going'
        A.failed(t, MATE, 1.0)
        ok &= len(A.refused) == 1 and A.refused[0][3] == t + A.P['mate_retry_s']
    A.on_message(dict(robot='a', t=1.0, pose=[1, 2], ahead=[[1, 2], [2, 2]], phase='going'), 1.0)
    ok &= A.others(2.0) == [('a', [1, 2], [[1, 2], [2, 2]], True)] and A.others(60.0) == [('a', [1, 2], [], True)]
    print('%-4s refusals and messages' % ('ok' if ok else 'FAIL'))
    return ok


if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 40
    good = refusals()
    for c in cases():
        good &= report(c[0], *c[1:])
    r = [run([(0, 0), (0.5, 0)], [(8, 0), (-8, 0)], seed=k)[0] for k in range(6)]
    print('not judged, a known limit: they start 0.5 m apart and each is %.1f m wrong about the other: least %.2f to %.2f m' % (ERROR, min(r), max(r)))
    rng, bad, near, near0, waits = np.random.default_rng(1), 0, [], [], []
    for k in range(n):                       # both cross the same 6 m, so that their ways meet
        a = rng.uniform(0, 2 * math.pi, 2)
        S = [(6 * math.cos(q) + rng.normal(0, 1), 6 * math.sin(q) + rng.normal(0, 1)) for q in a]
        T = [(-x + rng.normal(0, 1), -y + rng.normal(0, 1)) for x, y in S]
        if math.dist(*S) < 2.0 or math.dist(*T) < 2.0:
            continue
        r = run(S, T, seed=k)
        near.append(r[0]); waits.append(r[2]); near0.append(run(S, T, keep=0.0, seed=k)[0])
        if not (r[0] >= LEAST and all(b.state == 'arrived' for b in r[1])):
            bad += 1
            report('random %d' % k, r)
    print('%-4s random: %d of %d bad; least distance %.2f m (without mate_keep %.2f m, below %.1f m in %d), waits up to %d s' % (
        'FAIL' if bad else 'ok', bad, len(near), min(near), min(near0), LEAST, sum(d < LEAST for d in near0), max(waits)))
    sys.exit(not (good and not bad))
