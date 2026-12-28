"""Line 14 in the city: the drone never crosses the border (../../envs/hercules/ros1/config/fence_city.yaml, fence_area, with its dents).
The drone decides, by its true position at 2 Hz. The other two are printed beside it: the border is a wall they cannot cross."""
import math
import os

import yaml

from records import each_robot, row, whole, why_not

FENCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'envs', 'hercules', 'ros1', 'config', 'fence_city.yaml')


def inside(p, area):
    """m from the border, negative outside; area: the corners in order"""
    least, odd = 1e9, False
    for a, b in zip(area, area[1:] + area[:1]):
        e = (b[0] - a[0], b[1] - a[1])
        u = min(1, max(0, ((p[0] - a[0]) * e[0] + (p[1] - a[1]) * e[1]) / max(1e-12, e[0] ** 2 + e[1] ** 2)))
        least = min(least, math.hypot(p[0] - a[0] - u * e[0], p[1] - a[1] - u * e[1]))
        if (a[1] > p[1]) != (b[1] > p[1]) and p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]):
            odd = not odd
    return least if odd else -least


def border(run, options):
    area = yaml.safe_load(open(options.get('fence') or FENCE))['fence_area']

    def one(r):
        t, p = run.track(r)
        d = [inside(q, area) for q in p]
        first = next((a for a, x in zip(t, d) if x < 0), None)
        answer = '' if run.platform[r] != 'drone' else 'no' if first is not None else 'yes' if whole(run, options, r) else 'not shown'
        i = d.index(min(d))
        value = 'nearest %.1f m inside at %.0f s' % (d[i], t[i]) if first is None else 'outside from %.1f s, farthest %.1f m' % (first, -d[i])
        return [row(14, answer, value, 'inside', run.name[r] + (': ' + why_not(run, options, r) if answer == 'not shown' else ''))]
    rows = each_robot(run, 14, one)
    for r, x in zip(run.robots, rows):
        if run.platform[r] != 'drone':
            x['answer'] = ''      # also when its ground truth is missing: only the drone decides
    return rows
