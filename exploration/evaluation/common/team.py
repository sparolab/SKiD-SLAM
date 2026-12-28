"""Lines 2, 5 and 6: the gathering at the anchor and the first auction. Also: is a robot inside a border (line 14)?"""
import numpy as np

from records import TAIL_S, Missing, auctions, distance, each_robot, row, whole, why_not

NEAR_M = 6.0            # at the anchor: within this of it by the ground truth, or the robot's own word for its arrival
FIRST_AUCTION_S = 40.0  # the first auction comes at most this long after the last robot held the team


def _s(v):
    return 'never' if v is None else '%.0f s' % v


def judge(run, options, anchor):
    n, rows, missing, state = len(run.robots), [], [], {}
    for r in run.robots:          # each robot by itself: a missing record of one does not hide what the others show
        x = state[r] = dict(arrived=[], teams=[], rounds=None, radio=None)
        try:
            t, p = run.track(r)
            x['arrived'] += [a for a, q in zip(t, p) if distance(q[:2], anchor) < NEAR_M][:1]
            if t[-1] < run.end - TAIL_S:
                missing.append('ground truth of %s after %.0f s' % (r, t[-1]))
        except Missing as e:
            missing.append(str(e))
        try:
            x['teams'], x['rounds'], last = auctions(run, r)
            if last < run.end - TAIL_S:
                missing.append('coop_cbba_%s.jsonl after %.0f s' % (r, last))
        except Missing as e:
            missing.append(str(e))
        try:
            x['radio'] = run.jl('%s_rssi_inlet.jsonl' % r, must=True)
            x['arrived'] += [e['sim_s'] for e in x['radio'] if e.get('event') in ('wait_start', 'whole_team_arrival')][:1]
        except Missing as e:
            missing.append(str(e))
        x['whole'] = next((a for a, m in x['teams'] if m == n - 1), None)
        x['cut'] = bool(x['radio']) and x['radio'][-1]['sim_s'] < min(x['whole'] or run.end, run.end - TAIL_S)      # an early release would not be in it
        if x['cut']:
            missing.append('%s_rssi_inlet.jsonl after %.0f s' % (r, x['radio'][-1]['sim_s']))
    whole_at = [x['whole'] for x in state.values()]
    # something that has not happened is a no only when the run is long enough and the records go on to its end
    absent, gap = ('no' if whole(run, options) and not missing else 'not shown'), '; '.join(missing[:3])

    ok = None not in whole_at or all(x['arrived'] for x in state.values())
    rows.append(row(2, 'yes' if ok else absent, '; '.join('%s at the anchor %s, whole team %s' % (run.name[r], _s(min(x['arrived'], default=None)), _s(x['whole'])) for r, x in state.items()), '', '' if ok else gap))

    rounds = {r: x['rounds'] for r, x in state.items() if x['rounds']}
    before = sorted((a, run.name[r], h + 1) for r, v in rounds.items() for a, _, _, h in v if h < n - 1)
    entered = [next((t for t, _, _, h in rounds.get(r, []) if h == n - 1), None) for r in run.robots]
    auction = max(entered) if None not in entered else None
    numbers = sorted({v[0][1] for v in rounds.values()})
    value = 'first auction of the whole team %s, round %s' % (_s(auction), ' and '.join(str(x) for x in numbers) or '-')
    if before:
        rows.append(row(5, 'no', value, note='%d auction rounds before the whole team, the first at %.0f s by %s with %d robots' % ((len(before),) + before[0])))
    elif auction is None:
        rows.append(row(5, absent, value, '', gap))
    else:
        late = auction - max(whole_at) if None not in whole_at else None
        ok = len(numbers) == 1 and late is not None and late < FIRST_AUCTION_S
        rows.append(row(5, 'yes' if ok else 'no', value, 'one round, under %.0f s after the last robot held the team' % FIRST_AUCTION_S, '' if late is None else '%.0f s after' % late))

    early = ['%s at %.0f s (%s)' % (run.name[r], e['sim_s'], e.get('cause', '')) for r, x in state.items() for e in x['radio'] or []
             if e.get('event') in ('whole_team_release', 'wait_release') and e.get('cause') != 'team_joined']
    unread = [r for r, x in state.items() if not x['radio'] or x['rounds'] is None or x['cut']]
    if early or (None not in whole_at and not unread):
        rows.append(row(6, 'no' if early else 'yes', '%d early releases' % len(early), '0', '; '.join(early)))
    elif gap or not whole(run, options):
        rows.append(row(6, 'not shown', '0 early releases', '0', gap or 'the team was never whole yet'))
    else:      # nobody left early, and nobody could: whether the team came together is asked by lines 2 and 5
        rows.append(row(6, 'yes', '0 early releases', '0', 'the team was never whole, and no robot left the anchor before it'))
    return rows


def inside(run, polygon, options):
    """Line 14: per robot the smallest distance to the border, positive inside. polygon: convex, counter-clockwise, x y in m."""
    P = np.asarray(polygon, float)
    a, d = P, np.roll(P, -1, 0) - P

    def one(r):
        t, p = run.track(r)
        m = ((d[None, :, 0] * (p[:, None, 1] - a[None, :, 1]) - d[None, :, 1] * (p[:, None, 0] - a[None, :, 0])) / np.linalg.norm(d, axis=1)).min(1)
        i = m.argmin()
        answer = 'no' if m[i] <= 0 else 'yes' if whole(run, options, r) else 'not shown'
        return [row(14, answer, '%s: closest to the border %.0f m inside at %.0f s' % (run.name[r], m[i], t[i]), 'inside', why_not(run, options, r) if answer == 'not shown' else '')]
    return each_robot(run, 14, one)
