"""Line 11: each robot's own corrected position, as it was published at that time, against the true position of its LiDAR.
Corrected: the newest map correction not later than the sample, applied to the robot's odometry; the map is laid on the truth at the first sample."""
import bisect

import numpy as np

from records import TAIL_S, Missing, each_robot, pose6, row, whole

LIMIT_M = 2.0


def errors(run, r):
    """times, error of the odometry alone, error of the corrected position (m)"""
    run.need('skid_merge/events_%s.jsonl' % r)
    S = np.eye(4)
    if r not in run.mount:
        raise Missing('the LiDAR\'s place on %s' % run.platform[r])
    S[:3, 3] = run.mount[r]
    D = [d for d in run.gt if r in d.get('gt', {}) and r in d.get('lio', {})]
    if not D:
        raise Missing('odometry beside the ground truth of %s' % r)
    C = [(e['replay_time'], np.array(e['T_map_odom_latest'])) for e in run.jl('skid_merge/events_%s.jsonl' % r) if e.get('event') == 'intra_correction']
    times, out = [c[0] for c in C], []
    for d in D:
        i = bisect.bisect_right(times, d['t']) - 1
        true, P = (pose6(d['gt'][r]) @ S)[:3, 3], pose6(d['lio'][r])
        raw = np.linalg.norm((run.W[r] @ P)[:3, 3] - true)
        out.append((d['t'], raw, np.linalg.norm((run.W[r] @ C[i][1] @ P)[:3, 3] - true) if i >= 0 else raw))
    return np.array(out).T


def judge(run, options):
    def one(r):
        t, raw, fixed = errors(run, r)
        i, j = fixed.argmax(), raw.argmax()
        note = 'odometry alone %.2f m at %.0f s' % (raw[j], t[j])
        answer = 'no' if fixed[i] >= LIMIT_M else 'yes'
        if answer == 'yes' and (not whole(run, options) or t[-1] < run.end - TAIL_S):
            answer = 'not shown'
            note += '; the run is too short' if not whole(run, options) else '; its odometry or its ground truth ends at %.0f s' % t[-1]
        return [row(11, answer, '%s: at most %.2f m, at %.0f s' % (run.name[r], fixed[i], t[i]), '%g m' % LIMIT_M, note)]
    return each_robot(run, 11, one)
