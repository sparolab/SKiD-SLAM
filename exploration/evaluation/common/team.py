"""Lines 2, 5 and 6: the gathering at the anchor and the first auction. Also: is a robot inside a border (line 14)?"""
import numpy as np

from records import distance, first_team_auction, row

NEAR_M = 6.0            # at the anchor: within this of it by the ground truth, or the robot's own word for its arrival
FIRST_AUCTION_S = 40.0  # the first auction comes at most this long after the last robot held the team


def gathering(run, anchor):
    """per robot: when it was first at the anchor (or None), when it held the whole team, the teammates it held at most"""
    per, out = first_team_auction(run)[1], {}
    for r in run.robots:
        t, p = run.track(r)
        times = [a for a, q in zip(t, p) if distance(q[:2], anchor) < NEAR_M][:1]
        times += [e['sim_s'] for e in run.jl('%s_rssi_inlet.jsonl' % r, must=True) if e.get('event') in ('wait_start', 'whole_team_arrival')][:1]
        teams = per[r][0]
        out[r] = dict(arrived=min(times) if times else None, whole=next((a for a, m in teams if m == len(run.robots) - 1), None),
                      held=max([m for _, m in teams], default=0))
    return out


def _s(v):
    return 'never' if v is None else '%.0f s' % v


def judge(run, options, anchor):
    n, rows = len(run.robots), []
    g, (auction, per) = gathering(run, anchor), first_team_auction(run)
    whole = [x['whole'] for x in g.values()]
    ended = run.end - run.start >= options.get('length_s', 1000) - 1      # too short a run says nothing about what has not happened yet
    absent = 'no' if ended else 'not shown'

    ok = None not in whole or all(x['arrived'] is not None for x in g.values())
    rows.append(row(2, 'yes' if ok else absent, '; '.join('%s at the anchor %s, whole team %s' % (run.name[r], _s(x['arrived']), _s(x['whole'])) for r, x in g.items())))

    before = sorted((a, run.name[r], h + 1) for r in run.robots for a, _, _, h in per[r][1] if h < n - 1)
    first = {r: per[r][1][0] for r in run.robots if per[r][1]}
    numbers = sorted({x[1] for x in first.values()})
    value = 'first auction of the whole team %s, round %s' % (_s(auction), ' and '.join(str(x) for x in numbers) or '-')
    if before:
        rows.append(row(5, 'no', value, note='%d auction rounds before the whole team, the first at %.0f s by %s with %d robots' % ((len(before),) + before[0])))
    elif auction is None:
        rows.append(row(5, absent, value))
    else:
        late = auction - max(whole) if None not in whole else None
        ok = len(first) == n and len(numbers) == 1 and late is not None and late < FIRST_AUCTION_S
        rows.append(row(5, 'yes' if ok else 'no', value, 'one round, under %.0f s after the last robot held the team' % FIRST_AUCTION_S, '' if late is None else '%.0f s after' % late))

    early = ['%s at %.0f s (%s)' % (run.name[r], e['sim_s'], e.get('cause', '')) for r in run.robots for e in run.jl('%s_rssi_inlet.jsonl' % r)
             if e.get('event') in ('whole_team_release', 'wait_release') and e.get('cause') != 'team_joined']
    rows.append(row(6, 'no' if early else 'yes' if None not in whole else absent, '%d early releases' % len(early), '0', '; '.join(early)))
    return rows


def inside(run, polygon):
    """Line 14: per robot the smallest distance to the border, positive inside. polygon: convex, counter-clockwise, x y in m."""
    P, rows = np.asarray(polygon, float), []
    a, d = P, np.roll(P, -1, 0) - P
    for r in run.robots:
        t, p = run.track(r)
        m = ((d[None, :, 0] * (p[:, None, 1] - a[None, :, 1]) - d[None, :, 1] * (p[:, None, 0] - a[None, :, 0])) / np.linalg.norm(d, axis=1)).min(1)
        i = m.argmin()
        rows.append(row(14, 'yes' if m[i] > 0 else 'no', '%s: closest to the border %.0f m inside at %.0f s' % (run.name[r], m[i], t[i]), 'inside'))
    return rows
