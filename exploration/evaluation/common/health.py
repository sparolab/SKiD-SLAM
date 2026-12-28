"""Line 7: falls and programs that died, from the ground truth and launch.log"""
import re

import numpy as np

from records import TAIL_S, Missing, each_robot, log_times, row, whole, why_not

FALL_DEG = 45.


def dead(run, options):
    log = re.sub(r'\x1b\[[0-9;]*m', '', run.text('launch.log'))
    names = sorted(set(re.findall(r'\[([\w/.\-]+)\] process has died', log)))
    if not names and max([t for _, t in log_times(run)], default=0.) < run.end - TAIL_S:      # a later death would not be in it
        raise Missing('a part of launch.log')
    return [row(7, 'no' if names else 'yes' if whole(run, options) else 'not shown', '%d programs died' % len(names), '0', ', '.join(names[:8]))]


def falls(run, options, first_s=0.):
    """The larger of roll and pitch, truth at 2 Hz. first_s: time left out at the start (the robots are dropped onto the ground in Gazebo)"""
    def one(r):
        t, p = run.track(r)
        t, p = t[t >= first_s], p[t >= first_s]
        if not len(t):
            raise Missing('ground truth of %s after %g s' % (run.name[r], first_s))
        tilt = np.abs(p[:, 3:5]).max(1)
        i = tilt.argmax()
        answer = 'no' if tilt[i] >= FALL_DEG else 'yes' if whole(run, options, r) else 'not shown'
        return [row(7, answer, '%s: tilt at most %.1f deg at %.0f s' % (run.name[r], tilt[i], t[i]), '%g deg' % FALL_DEG, why_not(run, options, r) if answer == 'not shown' else '')]
    return each_robot(run, 7, one)
