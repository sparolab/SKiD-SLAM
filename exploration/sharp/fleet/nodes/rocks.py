"""Rocks from lidar scans, and the map of them (numpy / scipy only; rock_map.py is the ROS 2 node).

detect(): points above a smooth ground surface (ground_tangent.fit_surface, +-12 m) are grouped; a group is a rock when it is
high enough above the ground right around it and not wide and flat (terrain bumps: height / width 0.06-0.10, rocks from 0.23).
RockMap: one entry per rock, position = mean over the views weighted by points; registered from `min_views` views on.
`seen`: which sides were seen, SIDES bits, bit k = the side facing the map direction k * 15 deg. A view shows the sides within
90 deg of its direction (checked on recordings: right for 3 of 4 sides, a little too optimistic)."""
import numpy as np
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from ground_tangent import basis, fit_surface

SIDES = 24
DEFAULTS = dict(max_range=12.0, near=2.5, voxel=0.2, point_height=0.15, link=0.6, min_points=5, min_height=0.25,
                max_width=6.0, min_ratio=0.15, min_steep=0.7, gate=1.5, min_views=2, mate_radius=2.0)


def voxel(p, size):
    return p[np.unique(np.floor(p / size).astype(np.int64), axis=0, return_index=True)[1]]


def steepness(x, p):
    """How steep the points x get: 90th percentile of the largest rise / distance (0.15-0.6 m) from each to its neighbours in p."""
    q = p[(p[:, :2] > x[:, :2].min(0) - 0.7).all(1) & (p[:, :2] < x[:, :2].max(0) + 0.7).all(1)]
    d = np.hypot(x[:, None, 0] - q[None, :, 0], x[:, None, 1] - q[None, :, 1])
    rise = np.where((d > 0.15) & (d < 0.6), abs(x[:, None, 2] - q[None, :, 2]) / np.maximum(d, 1e-6), 0.0)
    return float(np.percentile(rise.max(1), 90)) if len(q) else 0.0


def detect(points, P, mates=()):
    """points: (N, 3) around the robot, turned level (world axes), robot at the origin. mates: (x, y) of other robots in the
    same frame. -> list of (x, y, height, width, points)."""
    p = points[np.maximum(abs(points[:, 0]), abs(points[:, 1])) < 12.0]
    if P['voxel'] > 0:
        p = voxel(p, P['voxel'])
    c = fit_surface(p) if len(p) > 50 else None
    if c is None:
        return []
    d = np.hypot(p[:, 0], p[:, 1])
    p = p[(d > P['near']) & (d < P['max_range'])]
    h = p[:, 2] - basis(p[:, 0], p[:, 1]) @ c
    up = h > P['point_height']
    r, hr, low, hl = p[up], h[up], p[~up], h[~up]
    if len(r) < P['min_points'] or not len(low):
        return []
    t = cKDTree(r[:, :2])
    _, label = connected_components(t.sparse_distance_matrix(t, P['link']), directed=False)
    tl, out = cKDTree(low[:, :2]), []
    for j in np.where(np.bincount(label) >= P['min_points'])[0]:
        x, top = r[label == j], hr[label == j].max()
        lo, hi = x[:, :2].min(0), x[:, :2].max(0)
        w, c0 = float((hi - lo).max()), (lo + hi) / 2
        around = tl.query_ball_point(c0, w / 2 + 1.5)
        top -= np.median(hl[around]) if len(around) >= 5 else 0.0
        if top < P['min_height'] or w > P['max_width'] or top / max(w, 1e-3) < P['min_ratio']:
            continue
        if any(np.hypot(*(c0 - np.asarray(m)[:2])) < P['mate_radius'] for m in mates):
            continue
        # A rock has faces steeper than the ground. Behind a crest the ground is hidden, the fitted surface is too low there and
        # bare terrain stands out by up to 0.8 m, but it stays as smooth as terrain is.
        if P['min_steep'] > 0 and steepness(x, p) < P['min_steep']:
            continue
        out.append((float(c0[0]), float(c0[1]), float(top), w, len(x)))
    return out


def sides_from(dx, dy, half_deg=90.0):
    """Bits of the sides seen from a place at (dx, dy) relative to the rock."""
    a = np.degrees(np.arctan2(dy, dx))
    k = np.arange(SIDES)
    return int(sum(1 << int(i) for i in k[abs((k * 360.0 / SIDES - a + 180) % 360 - 180) <= half_deg + 1e-6]))


class RockMap:
    def __init__(self, **params):
        self.P = {**DEFAULTS, **params}
        self.rocks, self.next_id = [], 1

    def add_view(self, points, origin, mates=(), stamp=0.0):
        """points as in detect(), origin: the robot in the map (x, y, z). One view counts once per rock: call it after the
        robot has moved. mates: (x, y) in the map. -> rocks seen now."""
        origin, seen = np.asarray(origin, float), []
        for x, y, h, w, n in detect(points, self.P, [np.asarray(m)[:2] - origin[:2] for m in mates]):
            x, y = x + origin[0], y + origin[1]
            near = min((r for r in self.rocks if self.same(r, x, y, w)), key=lambda r: np.hypot(r['x'] - x, r['y'] - y), default=None)
            if near is None:
                near = dict(id=self.next_id, x=x, y=y, height=h, width=w, points=n, views=0, seen=0, first=stamp, last=stamp)
                self.next_id += 1
                self.rocks.append(near)
            else:
                self.join(near, x, y, h, w, n)
            near['seen'] |= sides_from(origin[0] - near['x'], origin[1] - near['y'])
            if all(q is not near for q in seen):
                near.update(views=near['views'] + 1, last=stamp)
                seen.append(near)
            # The centre moves as more sides are seen: entries that now lie on this rock are the same rock (the older id stays).
            for r in [r for r in self.rocks if r is not near and self.same(near, r['x'], r['y'], r['width'])]:
                self.join(near, r['x'], r['y'], r['height'], r['width'], r['points'])
                near.update(id=min(near['id'], r['id']), views=max(near['views'], r['views']), first=min(near['first'], r['first']),
                            seen=near['seen'] | r['seen'])
                self.rocks.remove(r)
                seen = [q for q in seen if q is not r]
        return seen

    def same(self, r, x, y, w):
        return np.hypot(r['x'] - x, r['y'] - y) < max(self.P['gate'], max(r['width'], w) / 2)

    @staticmethod
    def join(r, x, y, h, w, n):
        t = r['points'] + n
        r.update(x=(r['x'] * r['points'] + x * n) / t, y=(r['y'] * r['points'] + y * n) / t, points=t,
                 height=max(r['height'], h), width=max(r['width'], w))

    def registered(self):
        return [r for r in self.rocks if r['views'] >= self.P['min_views']]
