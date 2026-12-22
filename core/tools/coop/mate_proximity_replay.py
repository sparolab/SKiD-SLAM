#!/usr/bin/env python3
"""mate_proximity_replay.py RUN_DIR [R ...]   (default R: 20 30 40)

How often SKID_MEET_MATE_PROXIMITY_M=R would have started a natural meeting in a stored run: a Python copy of
skid_coop's MeetingCoordinator proximity rule (meeting_coordinator.hpp: enter < R after the pair was seen apart, leave
> R + 5 m, the pair's 8 m gate, positions older than 6 s ignored, one meeting for all armed teammates in range), fed
per robot with what it would hold.

EVALUATION ONLY: the positions here are the run's ground truth (gt_lio_diag.jsonl), used to predict how often the
rule fires. The node itself never uses ground truth: it uses its own odometry and the teammate's pose received over
the link (gbplanner/coop/mate). The replay delivers a teammate's position every 2 s while the run's link to it was up
(link_state.csv), and starts at each robot's own first meeting_fusion_complete (the join). The frame transform's
error and the message delay are not modelled. Auction gap: a meeting waits until GAP s (default 60,
SKID_COOP_AUCTION_MIN_GAP_S of the run) after the robot's last meeting / join; the run's other rounds (consumed,
stall, ...) are not replayed, so "held by the gap" is a lower bound."""
import bisect
import csv
import json
import math
import os
import sys

SEP, MARGIN, MAX_AGE, PERIOD = 8.0, 5.0, 6.0, 2.0


def load(run):
    T, P = [], {}
    for line in open(os.path.join(run, 'gt_lio_diag.jsonl')):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        T.append(e['t'])
        for r, v in e['gt'].items():
            P.setdefault(r, {})[e['t']] = (v[0], v[1])
    robots = sorted(P)
    link = {}
    for row in csv.DictReader(open(os.path.join(run, 'link_state.csv'))):
        link.setdefault((row['src'], row['dst']), []).append((float(row['t']), row['up'] == '1'))
    joins = {}
    for r in robots:
        f = os.path.join(run, 'coop_cbba_%s.jsonl' % r)
        for line in open(f) if os.path.exists(f) else []:
            if '"meeting_fusion_complete"' in line:
                joins[r] = json.loads(line)['stamp_s']
                break
    return T, P, robots, link, joins


def up(link, src, dst, t):
    ch = link.get((src, dst), [])
    i = bisect.bisect_right([c[0] for c in ch], t) - 1
    return i >= 0 and ch[i][1]


def replay(T, P, robots, link, joins, R, gap):
    out = []
    st = {r: dict(fpos=None, last=joins.get(r, math.inf), mates={}) for r in robots}
    sent = {}
    for t in T:
        for r in robots:
            if r not in P or t not in P[r] or t < joins.get(r, math.inf):
                continue
            s, me = st[r], P[r][t]
            if s['fpos'] is None:
                s['fpos'] = me
            for m in robots:                       # the teammate's pose over the link, every PERIOD while it is up
                if m == r or t not in P[m] or t < joins.get(m, math.inf):
                    continue
                if t - sent.get((m, r), -1e9) >= PERIOD and up(link, m, r, t):
                    sent[(m, r)] = t
                    q = s['mates'].setdefault(m, dict(judged=False, near=False, armed=False, ref=None))
                    q['pos'], q['stamp'] = P[m][t], t
                    if q['ref'] is None:
                        q['ref'] = q['pos']
            moved = math.dist(me, s['fpos']) >= SEP
            best, names = None, []
            for m, q in sorted(s['mates'].items()):
                if t - q['stamp'] > MAX_AGE:
                    continue
                d = math.dist(me, q['pos'])
                q['d'] = d
                if not q['judged']:
                    q['judged'], q['near'] = True, d < R
                elif not q['near'] and d < R:
                    q['near'] = q['armed'] = True
                elif q['near'] and d > R + MARGIN:
                    q['near'] = q['armed'] = False
                if not (q['near'] and q['armed']):
                    continue
                names.append(m)
                moved = moved or math.dist(q['pos'], q['ref']) >= SEP
                if best is None or d < s['mates'][best]['d']:
                    best = m
            if best is None or not moved:
                continue
            if t - s['last'] < gap:
                s['held'] = s.get('held', 0) + 1
                continue
            out.append((t, r, best, tuple(names), s['mates'][best]['d']))
            s['fpos'], s['last'] = me, t
            for q in s['mates'].values():
                q['armed'], q['ref'] = False, q['pos']
    return out


def main():
    run = sys.argv[1]
    radii = [float(a) for a in sys.argv[2:]] or [20.0, 30.0, 40.0]
    gap = float(os.environ.get('GAP', 60))
    T, P, robots, link, joins = load(run)
    print('%s: %.0f-%.0f s, joins %s, auction gap %.0f s' % (os.path.basename(run.rstrip('/')), T[0], T[-1], joins, gap))
    for R in radii:
        ev = replay(T, P, robots, link, joins, R, gap)
        pairs, used = {}, set()
        for i, (t, r, m, names, d) in enumerate(ev):      # two-sided: the teammate starts one with this robot within 60 s
            for j, (t2, r2, m2, names2, _) in enumerate(ev):
                if j not in used and i not in used and r2 == m and r in names2 and abs(t2 - t) <= 60:
                    used.update((i, j))
                    pairs.setdefault(tuple(sorted((r, m))), []).append((min(t, t2), max(t, t2)))
        one = [e for i, e in enumerate(ev) if i not in used]
        print('R = %.0f m: %d fusion_complete events, %d two-sided meetings, %d one-sided' % (R, len(ev), len(used) // 2, len(one)))
        for p, ts in sorted(pairs.items()):
            print('   %s-%s: %s' % (p[0], p[1], ', '.join('%.0f s' % a if b - a < 1 else '%.0f/%.0f s' % (a, b) for a, b in ts)))
        for t, r, m, names, d in one:
            print('   one-sided: %s at %.0f s with %s (%.1f m)' % (r, t, m, d))


if __name__ == '__main__':
    main()
