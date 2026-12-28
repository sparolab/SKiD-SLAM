"""Lines 4 and 9: has every robot its teammates in the right place of its own map?

The error of teammate q in the frame of robot r: q's own odometry pose, brought into r's map with the frame that r published last,
against the same pose brought into the world directly. Both odometries are tied to the truth at the start, so what the two have
drifted apart since is in the number too."""
import itertools
import math

import numpy as np

from records import TAIL_S, Missing, auctions_whole, each_robot, first_team_auction, pose6, pose6_rad, row, tried, whole

LIMIT = 2.0    # m
EVERY = 10.0   # s


def _published(run, r):
    return [e for e in run.jl('skid_merge/fusion_%s.jsonl' % r, must=True) if e.get('event') == 'frames']


def _at(published, t):
    return next((e['frames'] for e in reversed(published) if e['replay_time'] <= t), {})


def _error(run, r, q, frame, t):
    """(distance, height part) in m"""
    times, poses = run.track(q, 'lio')
    p = np.array([np.interp(t, times, poses[:, k]) for k in range(3)] + [1.0])
    d = (run.W[r] @ pose6(np.r_[frame[:3], np.degrees(frame[3:6])]) @ p - run.W[q] @ p)[:3]
    return float(np.linalg.norm(d)), abs(float(d[2]))


def first_auction_frame(run, options):
    """Line 4"""
    t, _ = first_team_auction(run)
    if t is None:
        return [row(4, 'no' if whole(run, options) and auctions_whole(run) else 'not shown', '', '%g m' % LIMIT, 'no auction of the whole team')]

    def one(r):
        frames, rows = _at(_published(run, r), t), []
        for q in run.robots:
            if q == r:
                continue
            note = '%s in the frame of %s at %.1f s' % (run.name[q], run.name[r], t)
            if q not in frames:
                rows.append(row(4, 'no', 'not in its frame', '%g m' % LIMIT, note))
                continue
            rows += tried(4, lambda: [_first(_error(run, r, q, frames[q], t)[0], note)])
        return rows
    return each_robot(run, 4, one)


def _first(e, note):
    return row(4, 'yes' if e < LIMIT else 'no', '%.2f m' % e, '%g m' % LIMIT, note)


def common_frame(run, options):
    """Line 9, looked at every 10 s from the first auction to the end"""
    start, _ = first_team_auction(run)
    if start is None:
        return [row(9, 'not shown', '', '%g m' % LIMIT, 'no auction of the whole team, so nothing after it')]
    times = np.arange(start, run.end, EVERY)

    def pair(r, q, published):
        held = [(t, _at(published, t).get(q)) for t in times]
        e = [_error(run, r, q, f, t) + (t,) for t, f in held if f is not None]
        note = '%s in the frame of %s' % (run.name[q], run.name[r])
        if not e:
            return [row(9, 'not shown', '', '%g m' % LIMIT, note + ': no frame was published')]
        worst = max(e)
        if len(e) < len(times):
            note += '; no frame yet at %d of %d looks' % (len(times) - len(e), len(times))
        last = run.track(q, 'lio')[0][-1]
        if last < run.end - TAIL_S:
            note += '; the odometry of %s ends at %.0f s' % (run.name[q], last)
        return [row(9, 'no' if worst[0] >= LIMIT else 'yes' if whole(run, options) and last >= run.end - TAIL_S else 'not shown',
                    'median %.2f, largest %.2f m at %.0f s (height part %.2f), at the end %.2f' % (np.median([x[0] for x in e]), worst[0], worst[2], worst[1], e[-1][0]),
                    '%g m' % LIMIT, note)]

    def one(r):
        published = _published(run, r)
        return [x for q in run.robots if q != r for x in tried(9, pair, r, q, published)]
    return each_robot(run, 9, one)


def held(run):
    """{(r, q): (first, last)}: the first and the last frame of q that r published against the true one: (t, xy m, z m, rotation deg); () when there
    is none; the words of what is missing when the records do not tell"""
    out = {}
    for r, q in itertools.permutations(run.robots, 2):
        try:
            out[r, q] = tuple(_looks(run, r, q))
        except Missing as e:
            out[r, q] = str(e)
    return out


def _looks(run, r, q):
    have = [(e['replay_time'], e['frames'][q]) for e in _published(run, r) if q in e['frames']]
    true = np.linalg.inv(run.W[r]) @ run.W[q]
    for t, f in (have[0], have[-1]) if have else ():
        T = pose6_rad(f)
        turn = math.degrees(math.acos(max(-1., min(1., (np.trace(true[:3, :3].T @ T[:3, :3]) - 1) / 2))))
        yield t, float(np.linalg.norm(T[:2, 3] - true[:2, 3])), abs(float(T[2, 3] - true[2, 3])), turn
