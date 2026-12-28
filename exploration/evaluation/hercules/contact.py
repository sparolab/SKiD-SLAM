"""Line 10 in town and city: the gap between each robot's body box and every building, wall, car and object of the map, at each of the
200 true poses a second. A gap of 5 mm or less is a contact. Measured from 96 points round the sides of the body
box, at most 0.12 m apart along a side and 0.20 m in height: a thin corner between two points, or something on top of a body, can be missed."""
import json
import math

import numpy as np

from records import Missing, row, whole
from truth import BODY, Truth, matrices

CONTACT = .005    # m
NEAR = .76        # m, body centre to box: farther away no point of a body can touch
FLOOR = ('road', 'ramp', 'plane')   # boxes a robot drives on


def solid(boxes):
    return [b for b in boxes if b['kind'] not in FLOOR]


def in_box_axes(d, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([d[..., 0] * c + d[..., 1] * s, -d[..., 0] * s + d[..., 1] * c, d[..., 2]], -1)


def gaps(pose, size, box):
    """(indices of the poses near this box, their gaps in m; 0 = touching or inside)"""
    grid = np.linspace(-.5, .5, 9)
    points = np.array([(x * size[0], y * size[1], z * size[2]) for x in grid for y in grid for z in (-.5, 0, .5) if max(abs(x), abs(y)) == .5])
    yaw, half, centre = math.radians(box['yaw_deg']), np.array(box['size']) / 2, np.array(box['center'])
    outside = lambda d: np.linalg.norm(np.maximum(abs(in_box_axes(d, yaw)) - half, 0), axis=-1)
    near = np.flatnonzero(np.hypot(pose[:, 0] - centre[0], pose[:, 1] - centre[1]) < math.hypot(*box['size'][:2]) / 2 + .75)
    near = near[outside(pose[near, :3] - centre) < NEAR]
    gap = np.empty(len(near))
    for s in range(0, len(near), 4000):   # in pieces, for the memory
        p = pose[near[s:s + 4000]]
        gap[s:s + 4000] = outside(p[:, None, :3] + np.einsum('nij,mj->nmi', matrices(p[:, 3:7]), points) - centre).min(1)
    return near, gap


def contact(run, options):
    boxes, truth, rows = solid(json.load(open(options.get('map') or run.need('map.json')))['boxes']), Truth(run), []
    if not boxes:
        raise Missing('anything to touch in the map')
    for r in run.robots:
        least, touches = None, []
        for box in boxes:
            near, gap = gaps(truth.pose(r), BODY[run.platform[r]], box)
            if not len(near):
                continue
            if least is None or gap.min() < least[0]:
                least = (float(gap.min()), box['name'], truth.t[near[gap.argmin()]])
            t = truth.t[near[gap <= CONTACT]]
            if len(t):   # a pause of more than 5 s begins a new contact
                touches += ['%s at %.1f s' % (box['name'], part[0]) for part in np.split(t, np.flatnonzero(np.diff(t) > 5) + 1)]
        note = ': ' + ', '.join(touches) if touches else '; measured only while a box is within %g m of its centre' % NEAR + ('; ' + truth.gap if truth.gap else '')
        value = '%d contacts, ' % len(touches) + ('never this near' if least is None else 'smallest gap %.4f m to %s at %.0f s' % least)
        rows.append(row(10, 'no' if touches else 'yes' if whole(run, options) and not truth.gap else 'not shown', value, 'more than 5 mm', run.name[r] + note))
    return rows
