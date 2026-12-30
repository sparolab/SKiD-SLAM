#!/usr/bin/env python3
"""check_moved.py RUN_FOLDER [--by S] [--min M] [--robots robot1,robot2]   after or during a run; reads one file.

Says for each robot when it was first M metres (default 1.0) from its first recorded position, by the simulator's
own poses in <run>/gt_lio_diag.jsonl, and warns about a robot that was not by S seconds of simulation (default 60; in a start with TARE the Scout was 1 m away at 14.0 s and the ANYmal D at 24.5 s).
A warning only: the exit code is 0 unless the file cannot be read. A robot that stands for a whole run has a planner
whose waypoint does not reach it, or a navigation layer that does not take it; the record does not say which.
"""
import argparse
import json
import math
import os
import sys


def first_moved(lines, min_m):
    """{robot: (time first min_m from its first position or None, largest distance from it, last time read)}"""
    first, out = {}, {}
    for text in lines:
        try:
            row = json.loads(text)
        except ValueError:      # the last line of a run that is going may be half written
            continue
        for robot, pose in (row.get('gt') or {}).items():
            xy = (float(pose[0]), float(pose[1]))
            first.setdefault(robot, xy)
            d = math.dist(xy, first[robot])
            t_moved, far, _ = out.get(robot, (None, 0.0, 0.0))
            out[robot] = (row['t'] if t_moved is None and d >= min_m else t_moved, max(far, d), row['t'])
    return out


def report(moved, by_s, min_m, robots=None):
    lines = []
    for robot in sorted(robots or moved):
        if robot not in moved:
            lines.append('WARN %s has no pose in the record' % robot)
            continue
        t, far, last = moved[robot]
        if t is not None and t <= by_s:
            lines.append('ok   %s was %.1f m from its first position at t = %.1f s (looked for by %.0f s)' % (robot, min_m, t, by_s))
        elif last < by_s and t is None:
            lines.append('note %s: the record ends at %.1f s, before %.0f s; %.2f m from its first position so far' % (robot, last, by_s, far))
        else:
            lines.append('WARN %s was not %.1f m from its first position by %.0f s of simulation (%s; farthest %.2f m by %.1f s)' % (
                robot, min_m, by_s, 'first at t = %.1f s' % t if t is not None else 'never in the record', far, last))
    return lines


def main():
    a = argparse.ArgumentParser()
    a.add_argument('run')
    a.add_argument('--by', type=float, default=60.0)
    a.add_argument('--min', type=float, default=1.0)
    a.add_argument('--robots', default='')
    o = a.parse_args()
    path = o.run if os.path.isfile(o.run) else os.path.join(o.run, 'gt_lio_diag.jsonl')
    with open(path) as f:
        moved = first_moved(f, o.min)
    print('\n'.join(report(moved, o.by, o.min, [r for r in o.robots.split(',') if r] or None)))


if __name__ == '__main__':
    sys.exit(main())
