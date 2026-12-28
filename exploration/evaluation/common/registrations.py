"""Line 3: every registration between two robots that a robot's pose graph was given, against the ground truth.
Error: the distance between the source keyframe's true place and the place the registration gives it, each robot's odometry laid on the truth at
its start; so the drift of both robots is in it."""
import numpy as np

from records import Missing, row, whole

WRONG_M = 2.0
LIMIT = 'wrong: %g m or more' % WRONG_M


def crosses(run, r):
    """every registration in which robot r takes part, as its own merge logged it: robot, t, pair, error, given (to the graph), dropped"""
    out = []
    cross, verdict, given, dropped = {}, {}, set(), set()
    for e in run.jl('skid_merge/events_%s.jsonl' % r, must=True):
        if e.get('event') == 'cross':
            cross[e['cross_id']] = e
        elif e.get('event') == 'cross_verdict':
            verdict[e['cross_id']] = e['accepted']
    for e in run.jl('skid_merge/fusion_%s.jsonl' % r, must=True):
        if e.get('event') == 'pcm':
            given.add(e['cross_id'])
        elif e.get('event') == 'cross_dropped':
            dropped.add(e['cross_id'])
    for i, e in sorted(cross.items()):
        a, b = e['target_robot_id'], e['source_robot_id']
        if (a == r) == (b == r):
            continue
        put = run.W[a] @ np.array(e['X_target']) @ np.array(e['T'])
        true = run.W[b] @ np.array(e['X_source'])
        out.append(dict(robot=r, t=e.get('replay_time'), pair=(a, b), error=float(np.linalg.norm(put[:3, 3] - true[:3, 3])), given=i in given, dropped=i in dropped,
                        accepted=verdict.get(i)))
    return out


def judge(run, options):
    X, missing = [], []
    for r in run.robots:
        try:
            X += crosses(run, r)
        except Missing as e:
            missing.append(str(e))
    used = [x for x in X if x['given']]
    wrong = [x for x in used if x['error'] >= WRONG_M]
    seen = '%d given to the pose graphs, largest error %.2f m' % (len(used), max([x['error'] for x in used] or [0]))
    if wrong:
        w = max(wrong, key=lambda x: x['error'])
        return [row(3, 'no', '%d wrong of %s' % (len(wrong), seen), LIMIT, 'the worst: %s, %s and %s, at %.0f s' % (run.name[w['robot']], run.name[w['pair'][0]], run.name[w['pair'][1]], w['t']))]
    if missing and not used:
        raise Missing(missing[0].split(': ', 1)[1], missing[0].split(':')[0])
    if not used:
        return [row(3, 'not shown', 'no registration was given to a pose graph', LIMIT)]
    note = '; '.join(missing) or ('' if whole(run, options) else 'the run is too short')
    return [row(3, 'not shown' if note else 'yes', '0 wrong of ' + seen, LIMIT, note)]
