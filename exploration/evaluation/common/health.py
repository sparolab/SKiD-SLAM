"""Line 7: falls and programs that died, from the ground truth and launch.log"""
import glob
import os
import re

import numpy as np

from records import TAIL_S, Missing, each_robot, log_times, row, whole, why_not

FALL_DEG = 45.


NAME = r'\[([\w/.\-]+)\]'
DEATH = re.compile(NAME + r':? process has died|REQUIRED process ' + NAME + ' has died')
CLOSING_1 = re.compile(r'ProcessMonitor\.shutdown|killing on exit')               # ROS 1: roslaunch begins to end its programs
CLOSING_2 = re.compile(r'signal_handler\(SIGINT|user interrupted with ctrl-c')    # ROS 2: the same


def died(run):
    """(programs that died before the run was stopped, programs that died while it closed), by the logs of the launch program. It has two
    forms: '[name] process has died', and for a program with required="true", whose death ends the run, 'REQUIRED process [name] has died!'.
    What came first is taken from the order of the lines:
    - ROS 1: in roslaunch's own log (ros_logs/<id>/roslaunch-*.log), which has every line in order and with its time. Not in launch.log:
      the reports of deaths go there through a buffer and can stand hundreds of lines too late, behind the end of the run.
    - ROS 2: in launch.log, which has them in order.
    - ROS 1 without roslaunch's own log: the order is not known, and each death counts as one before the stop."""
    def split(text, closing):
        text = re.sub(r'\x1b\[[0-9;]*m', '', text)
        end = closing.search(text) if closing else None
        end = end.start() if end else len(text)
        found = [(m.start() < end, m[1] or m[2]) for m in DEATH.finditer(text)]
        before = {n for early, n in found if early}
        return before, {n for early, n in found if not early} - before

    text = run.text('launch.log')
    own = sorted(glob.glob(os.path.join(glob.escape(run.path), 'ros_logs', '*', 'roslaunch-*.log')))
    if CLOSING_2.search(text):
        before, closing = split(text, CLOSING_2)
    else:
        before, closing = set(), set()
        for log in own:
            b, c = split(open(log, errors='replace').read(), CLOSING_1)
            before, closing = before | b, closing | c
        before |= split(text, None)[0] - closing      # what only launch.log has
    return sorted(before), sorted(closing - before)


def dead(run, options):
    names, closing = died(run)
    if not names and max([t for _, t in log_times(run)], default=0.) < run.end - TAIL_S:      # a later death would not be in it
        raise Missing('a part of launch.log')
    note = ', '.join(names[:8]) + ('; ' if names and closing else '') + ('died while closing: ' + ', '.join(closing[:8]) if closing else '')
    return [row(7, 'no' if names else 'yes' if whole(run, options) else 'not shown', '%d programs died' % len(names), '0', note)]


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
