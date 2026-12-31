"""Route to a goal over the ground a robot knows (numpy / scipy only; goto.py is the ROS 2 node).

Ground remembers the robot's travel maps in a grid that stays fixed in its map frame: CUTE's cost, and the slope of the plane
through the elevations within the footprint. route() is one shortest path over that grid:
  - a cell is closed when cost or slope is over the limit anywhere within the footprint radius;
  - open cells of another robot's driven track cost least and may be unknown: something wider has been there. So the path joins
    the track, follows it and leaves it where that is cheapest;
  - other unknown cells cost most. The path may be planned across them, but Route.ready ends before the first one: the robot
    goes that far, sees more, and the route is planned again.
With mate_keep > 0 the ground within mate_keep m of the other walking robots (Ground.mates) is closed too, see Walk.step."""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

DEFAULTS = dict(radius=0.5, max_slope_deg=15.0, max_cost=0.4, track_half_width=0.7, goal_tolerance=0.5, margin=8.0, hole_cells=4, trust=5.0,
                mate_keep=0.0, mate_reach=5.0)
TRACK, KNOWN, UNKNOWN, COST = 1.0, 1.5, 4.0, 2.0     # weight of a metre: on the track, beside it, unknown; COST x cost / max_cost on top
NEAR = 20.0                                          # on top, beside another robot
MATE = 'another robot in the way'


@dataclass
class Route:
    points: np.ndarray      # (N, 2) from the robot to the goal
    ready: int              # points[:ready] cross no unknown ground
    weight: float
    length: float


def slopes(z, res, radius):
    """Slope [deg] of the least-squares plane through the finite elevations of a (2k + 1)^2 window, k * res >= radius."""
    k = max(1, int(np.ceil(radius / res - 1e-6)))
    ok = np.isfinite(z)
    u = np.arange(-k, k + 1) * res
    one, zz = np.ones(2 * k + 1), np.where(ok, z, 0.0)
    s = lambda a, p, q: ndimage.correlate1d(ndimage.correlate1d(a, p, 0, mode='constant'), q, 1, mode='constant')
    o = ok.astype(float)
    n, x, y, xx, yy, xy = s(o, one, one), s(o, u, one), s(o, one, u), s(o, u * u, one), s(o, one, u * u), s(o, u, u)
    A = np.stack([xx, xy, x, xy, yy, y, x, y, n], -1).reshape(z.shape + (3, 3))
    b = np.stack([s(zz, u, one), s(zz, one, u), s(zz, one, one)], -1)
    good = ok & (n >= 0.3 * (2 * k + 1) ** 2) & (np.linalg.det(A) > 1e-6)
    out = np.full(z.shape, np.nan)
    if good.any():
        g = np.linalg.solve(A[good], b[good][..., None])[:, :2, 0]
        out[good] = np.degrees(np.arctan(np.hypot(*g.T)))
    return out


class Ground:
    def __init__(self, res, **params):
        self.res, self.P = res, {**DEFAULTS, **params}
        self.lo = np.zeros(2, int)                      # cell index (floor(x / res)) of cost[0, 0]
        self.cost = self.slope = self.z = np.full((1, 1), np.nan)
        self.free = np.zeros((1, 1), bool)              # may be entered unknown (free_around)
        self.shut = np.zeros((1, 1), bool)              # unknown and never came into view (shut_around)
        self.mates = np.zeros((0, 2))                   # places to keep mate_keep m away from: other robots and the ways they are about to walk

    def cell(self, p):
        return np.floor(np.asarray(p, float) / self.res + 1e-6).astype(int)

    def centre(self, c):
        return (np.asarray(c) + 0.5) * self.res

    def cover(self, lo, hi):
        """Grow the grid to the cells lo..hi."""
        a, b = np.maximum(self.lo - lo, 0), np.maximum(np.asarray(hi) + 1 - self.lo - self.cost.shape, 0)
        if a.any() or b.any():
            pad = [(a[0], b[0]), (a[1], b[1])]
            self.cost, self.slope, self.z = (np.pad(m, pad, constant_values=np.nan) for m in (self.cost, self.slope, self.z))
            self.free, self.shut, self.lo = np.pad(self.free, pad), np.pad(self.shut, pad), self.lo - a

    def add_map(self, centre, cost, elevation=None, robot=None):
        """cost, elevation: arrays [i, j] with x falling along i and y along j (grid_map without its ring buffer). Only what lies
        within `trust` m of the robot (x, y) is taken: a humanoid sways, its heights are off by 0.1-0.3 m from 5 m on, and half
        of the open ground at 8-12 m read as too rough (recorded on MARE). Farther ground is unknown until the robot is near."""
        if robot is not None:
            x, y = (c + (n / 2 - 0.5 - np.arange(n)) * self.res for c, n in zip(centre, np.shape(cost)))
            far = np.hypot(x[:, None] - robot[0], y[None, :] - robot[1]) > self.P['trust']
            cost, elevation = (None if a is None else np.where(far, np.nan, a) for a in (cost, elevation))
        n, k = np.array(cost.shape), max(1, int(np.ceil(self.P['radius'] / self.res - 1e-6)))
        lo = np.round(np.asarray(centre) / self.res - n / 2).astype(int)
        self.cover(lo - 2 * k, lo + n - 1 + 2 * k)
        i, j = lo - self.lo
        for mem, new in ((self.cost, cost), (self.z, elevation)):
            if new is not None:
                new = np.asarray(new, float)[::-1, ::-1]
                part, seen = mem[i:i + n[0], j:j + n[1]], np.isfinite(new)
                part[seen] = new[seen]
        if elevation is not None:                       # from the remembered elevations: a rock's edge may be in an older map only
            z = self.z[i - 2 * k:i + n[0] + 2 * k, j - 2 * k:j + n[1] + 2 * k]
            self.slope[i - k:i + n[0] + k, j - k:j + n[1] + k] = slopes(z, self.res, self.P['radius'])[k:-k, k:-k]

    def free_around(self, p, r):
        """The ground around a robot that has not walked yet, which its lidar cannot see: it may be entered unknown."""
        self.disk('free', p, r)

    def shut_around(self, p, r):
        """Unknown ground that does not come into view from here: closed until it is seen."""
        self.disk('shut', p, r)

    def near_mate(self, p):
        return bool(len(self.mates)) and float(np.hypot(*(self.mates - p).T).min()) < self.P['mate_keep']

    def disk(self, name, p, r):
        k = int(np.ceil(r / self.res))
        c = self.cell(p)
        self.cover(c - k, c + k)
        d = np.arange(-k, k + 1) * self.res
        i, j = c - k - self.lo
        getattr(self, name)[i:i + 2 * k + 1, j:j + 2 * k + 1] |= np.hypot(d[:, None], d[None, :]) <= r

    def weights(self, start, goal, track=None, slope_limit=True, margin=None, extent=None):
        """-> first cell, weight of a metre per cell (inf: closed), cells that may be entered now."""
        P, res = self.P, self.res
        pts = [np.asarray(start, float), np.asarray(goal, float)]
        if track is not None and len(track):
            track = np.asarray(track, float).reshape(-1, 2)
            pts += [track.min(0), track.max(0)]
        if extent is not None:
            pts += [extent.min(0), extent.max(0)]
        lo, hi = self.cell(np.min(pts, 0) - (margin or P['margin'])), self.cell(np.max(pts, 0) + (margin or P['margin']))
        self.cover(lo, hi)
        (i, j), (n, m) = lo - self.lo, hi - lo + 1
        cost, slope, free, shut = (a[i:i + n, j:j + m] for a in (self.cost, self.slope, self.free, self.shut))
        near = lambda a, r: ndimage.distance_transform_edt(~a) * res <= r + 1e-6 if a.any() else np.zeros(a.shape, bool)
        X = np.stack(np.meshgrid(*(self.centre(lo[k] + np.arange((n, m)[k])) for k in (0, 1)), indexing='ij'), -1)
        known = np.isfinite(cost)
        bad = known & (cost > P['max_cost'])
        if slope_limit:
            bad |= np.isfinite(slope) & (slope > P['max_slope_deg'])
        closed = near(bad, P['radius'])
        # The robot stands where it stands: around it only the closed cells themselves count, not their surroundings.
        here = np.hypot(*(X - pts[0]).transpose(2, 0, 1)) <= P['radius'] + res
        closed[here] = bad[here]
        c0 = tuple(self.cell(pts[0]) - lo)
        closed[c0] = False
        on = np.zeros(known.shape, bool)
        if track is not None and len(track):
            on = cKDTree(resample(track, res)).query(X.reshape(-1, 2), distance_upper_bound=P['track_half_width'])[0].reshape(on.shape) < np.inf
        # A hole of a few cells in seen ground is no unknown ground.
        part, count = ndimage.label(~known & ~free, np.ones((3, 3)))
        dark = np.r_[False, np.bincount(part.ravel(), minlength=count + 1)[1:] > P['hole_cells']][part]
        open_now = on | here | ~near(dark, P['radius'])
        w = np.where(on, TRACK, np.where(open_now, KNOWN, UNKNOWN)) + COST * np.where(known, np.clip(cost, 0, P['max_cost']), 0.0) / P['max_cost']
        w[closed | (shut & ~known & ~on)] = np.inf
        for q in self.mates:
            now, d = float(np.hypot(*(q - pts[0]))), np.hypot(*(X - q).transpose(2, 0, 1))
            if now < P['mate_reach']:                   # one farther away will be elsewhere when this robot gets there
                w[d < min(P['mate_keep'], now - res)] = np.inf
                w += NEAR * np.clip(1 - d / P['mate_keep'], 0, None)      # too near already: straight away from it, not round it
        w[c0] = min(w[c0], UNKNOWN)
        return lo, w, open_now

    def route(self, start, goal, track=None):
        """-> (Route or None, reason)."""
        for margin in (self.P['margin'], 3 * self.P['margin']):   # the long way round only when there is no other
            lo, w, open_now = self.weights(start, goal, track, margin=margin)
            path, why = self.shortest(lo, w, start, goal)
            if path is not None:
                break
        else:
            lo, flat, _ = self.weights(start, goal, track, slope_limit=False, margin=margin)
            return None, 'too steep' if self.shortest(lo, flat, start, goal)[0] is not None else why
        cells, weight = path
        p = self.straighten(self.centre(cells + lo), lo, w, open_now)
        p[0] = start
        if np.linalg.norm(p[-1] - goal) <= self.res:
            p[-1] = goal
        p = resample(p, self.res)
        c = self.cell(p) - lo
        dark = ~open_now[c[:, 0], c[:, 1]]
        return Route(p, int(dark.argmax()) if dark.any() else len(p), weight, float(np.hypot(*np.diff(p, axis=0).T).sum())), ''

    def shortest(self, lo, w, start, goal):
        ok = np.isfinite(w)
        X = np.argwhere(ok)
        d = np.hypot(*(self.centre(X + lo) - goal).T)
        if not len(X) or d.min() > self.P['goal_tolerance']:
            return None, 'goal on closed ground'
        num = np.full(w.shape, -1)
        num[ok] = np.arange(len(X))
        A, B, D = [], [], []
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
            a = num[:num.shape[0] - di, max(0, -dj):num.shape[1] - max(0, dj)]
            b = num[di:, max(0, dj):num.shape[1] - max(0, -dj)]
            k = (a >= 0) & (b >= 0)
            a, b = a[k], b[k]
            A.append(a); B.append(b)
            D.append((w[ok][a] + w[ok][b]) / 2 * self.res * np.hypot(di, dj))
        A, B, D = map(np.concatenate, (A, B, D))
        src = int(d.argmin())
        dist, before = dijkstra(coo_matrix((D, (A, B)), shape=(len(X),) * 2).tocsr(), directed=False, indices=src, return_predecessors=True)
        k = num[tuple(self.cell(start) - lo)]
        if not np.isfinite(dist[k]):
            return None, 'no route'
        total, out = float(dist[k]), [k]
        while k != src:
            k = before[k]
            out.append(k)
        return (X[out], total), ''

    def line_weight(self, a, b, lo, w):
        n = max(2, int(np.ceil(np.hypot(*(b - a)) / (self.res / 2))) + 1)
        c = self.cell(a + (b - a) * np.linspace(0, 1, n)[:, None]) - lo
        return w[c[:, 0], c[:, 1]].mean() * np.hypot(*(b - a))

    def straighten(self, p, lo, w, open_now, ahead=40):
        """Straight pieces wherever they are not worse than the steps from cell to cell, and none from known into unknown ground."""
        c = self.cell(p) - lo
        run = np.r_[0, np.cumsum(open_now[c[1:, 0], c[1:, 1]] != open_now[c[:-1, 0], c[:-1, 1]])]
        sofar = np.r_[0, np.cumsum([self.line_weight(a, b, lo, w) for a, b in zip(p, p[1:])])]
        out, i = [0], 0
        while i < len(p) - 1:
            j = min(len(p) - 1, i + ahead)
            while j > i + 1 and (run[j] != run[i] or self.line_weight(p[i], p[j], lo, w) > 1.01 * (sofar[j] - sofar[i])):
                j -= 1
            out.append(j)
            i = j
        return p[out].copy()

    def still_open(self, points, start, goal, track=None):
        """Weight of the way along these points now (inf: closed), and how many of them may be entered now."""
        lo, w, open_now = self.weights(start, goal, track, extent=points)
        c = np.clip(self.cell(points) - lo, 0, np.array(w.shape) - 1)
        v, dark = w[c[:, 0], c[:, 1]], ~open_now[c[:, 0], c[:, 1]]
        step = np.hypot(*np.diff(points, axis=0).T)
        return float((step * (v[1:] + v[:-1]) / 2).sum()) if len(points) > 1 else 0.0, int(dark.argmax()) if dark.any() else len(points)


def keep_off(mates):
    """Places to keep away from, see Walk.step."""
    out = [np.zeros((0, 2))]
    for at, ahead, first in mates:
        at, ahead = np.asarray(at, float).reshape(1, 2), np.asarray(ahead, float).reshape(-1, 2)
        way = resample(np.r_[at, ahead], 0.5) if len(ahead) else at
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(way, axis=0).T))]
        out.append(way if first else way[s <= 1.0])
    return np.concatenate(out)


def resample(p, step):
    """Points at most `step` apart along the polyline p, corners kept."""
    p = np.asarray(p, float)
    out = [p[:1]]
    for a, b in zip(p, p[1:]):
        n = max(1, int(np.ceil(np.hypot(*(b - a)) / step - 1e-6)))
        out.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
    return np.concatenate(out)


class Walk:
    """When to plan, what to send and when it is over: step() per tick -> (points to send or None, state, reason)."""

    def __init__(self, ground, goal, yaw, arrive_m=1.0, arrive_rad=0.3, still_s=20.0, still_m=0.3, better=0.8, sure_s=5.0, detour=2.5, detour_m=10.0,
                 mate_wait_s=30.0):
        self.G, self.goal, self.yaw = ground, np.asarray(goal, float), yaw
        self.ARRIVE, self.RAD, self.STILL_S, self.STILL_M, self.BETTER = arrive_m, arrive_rad, still_s, still_m, better
        self.route, self.sent, self.way, self.last, self.mark, self.tries = None, None, 0.0, None, None, 0
        self.DETOUR, self.limit = (detour, detour_m), None        # longest way, set by the straight distance at the start
        self.SURE, self.refused = sure_s, None                    # since when there is no route
        self.tried = 0.0                                          # way walked at the last try
        self.here = False                                         # the last path was turn_here's
        self.left = float(np.inf)
        self.WAIT, self.waiting = mate_wait_s, None               # since when another robot is in the way

    def ahead(self, p, way=4.0):
        """The next `way` m this robot is about to walk, for the others; empty when it stands."""
        if self.route is None or self.sent is None or self.waiting is not None:
            return np.zeros((0, 2))
        pts = self.route.points[:self.route.ready]
        if not len(pts):
            return pts
        pts = pts[int(np.hypot(*(pts - p).T).argmin()):]
        return pts[np.r_[0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))] <= way]

    def in_the_way(self, t, pose, p):
        """There is a route, but another robot is on it or at the goal: stand and look again every step."""
        first, self.waiting = self.waiting is None, t if self.waiting is None else self.waiting
        self.mark, self.refused = (t, p, pose[2]), None           # standing is no lack of progress here
        self.route = self.sent = None
        if t - self.waiting >= self.WAIT:
            return None, 'failed', MATE
        return np.zeros((0, 2)) if first else None, 'driving', 'waiting: ' + MATE

    def step(self, t, pose, track=None, mates=()):
        """mates: [(x, y), way ahead (n, 2), it goes first] of the other robots, in this robot's frame. Both keep off the place where the
        other one is and off the first metre of its way; the one that does not go first keeps off the whole way it was told. Where
        that leaves no route it stands until the other one has passed, at most mate_wait_s."""
        if self.G.P['mate_keep'] > 0:
            self.G.mates = keep_off(mates)
        p, th = np.asarray(pose[:2], float), pose[2]
        self.way += 0.0 if self.last is None else float(np.hypot(*(p - self.last)))
        self.last = p
        off = float(np.hypot(*(p - self.goal)))
        self.limit = self.limit or self.DETOUR[0] * off + self.DETOUR[1]
        turn = abs((self.yaw - th + np.pi) % (2 * np.pi) - np.pi)
        if self.mark is None or np.hypot(*(p - self.mark[1])) > self.STILL_M or abs((th - self.mark[2] + np.pi) % (2 * np.pi) - np.pi) > 0.3:
            self.mark = (t, p, th)
        still = t - self.mark[0]
        whole = self.sent is not None and self.sent[1]            # the path to the goal itself is out
        if off <= self.ARRIVE:                                    # there, whatever the map says about the goal's cell
            self.left = off
            if turn <= self.RAD and still >= 3.0:
                return None, 'arrived', ''
            if not whole and still >= 3.0:
                return self.turn_here(p)
        if off <= self.ARRIVE and self.G.near_mate(self.goal) and not (whole and self.here):
            return self.turn_here(p)                              # near enough; the last metre belongs to the other robot
        if whole and off <= self.ARRIVE and still < self.STILL_S:
            return None, 'driving', ''                            # the follower ends the path and turns; a new path would disturb it
        if still >= self.STILL_S:
            self.tries = 1 if self.way - self.tried > 5.0 else self.tries + 1
            self.tried, self.mark, self.sent = self.way, (t, p, th), None      # send again
            r = self.route
            ahead = r is not None and r.ready < len(r.points)
            if self.tries >= 3 * (1 + ahead):
                return None, 'failed', 'no progress' + (': unknown ground ahead' if ahead else '')
            if ahead:                                             # it does not come into view: look for another way
                self.G.shut_around(r.points[r.ready], 2.0)
                self.route = None
        old = self.route
        if old is not None:                                       # what is left of the old route
            k = int(np.hypot(*(old.points - p).T).argmin())
            pts = np.concatenate([[p], old.points[k + 1:]]) if k + 1 < len(old.points) else old.points[-1:]
            weight, ready = self.G.still_open(pts, p, self.goal, track)
            old = Route(pts, ready, weight, float(np.hypot(*np.diff(pts, axis=0).T).sum()))
        new, why = self.G.route(p, self.goal, track)
        if new is not None and self.way + new.length > self.limit:
            new, why = None, 'no route: detour of %.0f m' % (self.way + new.length)
        if new is None and off <= self.ARRIVE:
            return self.turn_here(p)
        if new is None and len(self.G.mates):                     # is it the other robot, or the ground?
            mates, self.G.mates = self.G.mates, np.zeros((0, 2))
            alone, _ = self.G.route(p, self.goal, track)
            self.G.mates = mates
            if alone is not None and self.way + alone.length <= self.limit:
                return self.in_the_way(t, pose, p)
        self.waiting = None
        if new is None:                                           # stop; final when it holds for sure_s: single maps show closed cells that are open
            first, self.refused = self.refused is None, t if self.refused is None else self.refused
            if t - self.refused >= self.SURE:
                return None, 'failed', why
            self.route = self.sent = None
            return np.zeros((0, 2)) if first else None, 'driving', 'checking: ' + why
        self.refused = None
        keep = old is not None and new.weight > self.BETTER * old.weight
        self.route = old if keep else new
        self.left = self.route.length
        r = self.route
        if r.ready < 2:
            return None, 'driving', ''                            # nothing known ahead: wait for the map
        end, full = r.points[r.ready - 1], r.ready == len(r.points)
        if keep and self.sent is not None and full == self.sent[1] and np.hypot(*(end - self.sent[0])) < 0.5:
            return None, 'driving', ''
        self.sent, self.here = (end, full), False
        return r.points[:r.ready], 'driving', ''

    def turn_here(self, p):
        """The robot stays where it is and turns to the goal's heading."""
        self.sent, self.here, self.waiting = (p, True), True, None
        return p[None], 'driving', ''
