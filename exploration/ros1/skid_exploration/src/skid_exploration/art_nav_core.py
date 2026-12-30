"""Logic of the ART navigation adapter (art_nav_adapter.py), without ROS.

Its parts, tested in test/art/test_art_nav_core.py and, for the options, in the test_art_*.py beside it:

  grid maps    conversion of a grid_map layer, hole filling and the fill under the robot
  geometry     goal clipping to the map window, targets short of the goal, ART path -> follower path
  KeepWay      SKID_ART_KEEP_WAY: whether the robot stays on its way or takes the one ART has just answered with
  Navigator    which target to plan for, when a path is valid, and the state published on
               /<robot>/planner_adapter/status (IDLE, PLANNING, FOLLOWING, REACHED, UNREACHABLE, HOLD)

All positions are in the robot's map frame (<robot>/map) and refer to the body (torso) centre.
"""
import math

import numpy as np

STATES = ('IDLE', 'PLANNING', 'FOLLOWING', 'REACHED', 'UNREACHABLE', 'HOLD')


# ------------------------------------------------------------------------------------------------ grid maps
def layer_to_array(data, cols, rows, outer_start=0, inner_start=0):
    """grid_map layer (Float32MultiArray: column-major, circular buffer) -> z[i, j], x growing with i, y with j.

    grid_map stores matrix(row, col) with row 0 at +x and column 0 at +y; outer_start/inner_start are the first
    row and column of the circular buffer."""
    m = np.asarray(data, np.float32).reshape(cols, rows).T
    if outer_start or inner_start:
        m = np.roll(m, (-int(outer_start), -int(inner_start)), axis=(0, 1))
    return np.ascontiguousarray(m[::-1, ::-1])


def array_to_layer(z):
    """Inverse of layer_to_array for a buffer that starts at (0, 0): flat column-major data."""
    return np.asarray(z, np.float32)[::-1, ::-1].T.ravel()


class Grid:
    """A height map window: z[i, j] is the cell centred at (x0 + (i + 0.5) res, y0 + (j + 0.5) res)."""

    def __init__(self, z, res, cx, cy):
        self.z = z
        self.res = float(res)
        self.nx, self.ny = z.shape
        self.cx, self.cy = float(cx), float(cy)
        self.x0 = self.cx - 0.5 * self.nx * self.res
        self.y0 = self.cy - 0.5 * self.ny * self.res

    def index(self, x, y):
        i, j = int(math.floor((x - self.x0) / self.res)), int(math.floor((y - self.y0) / self.res))
        return (i, j) if 0 <= i < self.nx and 0 <= j < self.ny else None

    def height(self, x, y):
        ij = self.index(x, y)
        return float(self.z[ij]) if ij is not None else float('nan')

    def centres(self):
        x = self.x0 + (np.arange(self.nx) + 0.5) * self.res
        y = self.y0 + (np.arange(self.ny) + 0.5) * self.res
        return x[:, None], y[None, :]

    def known_near(self, x, y, radius):
        """True if a measured or filled cell lies within radius of (x, y)."""
        k = int(math.ceil(radius / self.res))
        i, j = int(math.floor((x - self.x0) / self.res)), int(math.floor((y - self.y0) / self.res))
        a0, a1, b0, b1 = max(i - k, 0), min(i + k + 1, self.nx), max(j - k, 0), min(j + k + 1, self.ny)
        if a0 >= a1 or b0 >= b1:
            return False
        xs = self.x0 + (np.arange(a0, a1) + 0.5) * self.res
        ys = self.y0 + (np.arange(b0, b1) + 0.5) * self.res
        near = np.hypot(xs[:, None] - x, ys[None, :] - y) <= radius + 0.5 * self.res
        return bool((np.isfinite(self.z[a0:a1, b0:b1]) & near).any())

    def ground_pose(self, x, y, yaw, radius, band=0.3, residual=0.08, max_tilt=math.radians(25.0)):
        """The ground the robot stands on at (x, y): height there, roll and pitch (rad, in the heading frame) of
        the plane through the cells within radius. Cells more than band from the median height (a wall or a kerb
        next to the robot) and, after a first fit, cells more than residual off the plane are left out.
        (nan, 0, 0) if fewer than three cells are known."""
        xs, ys = self.centres()
        sel = (np.hypot(xs - x, ys - y) <= radius) & np.isfinite(self.z)
        if int(sel.sum()) < 3:
            return float('nan'), 0.0, 0.0
        px = np.broadcast_to(xs, self.z.shape)[sel] - x
        py = np.broadcast_to(ys, self.z.shape)[sel] - y
        pz = self.z[sel].astype(np.float64)
        keep = np.abs(pz - np.median(pz)) <= band
        coef = None
        for _ in range(2):
            if int(keep.sum()) < 3:
                break
            a = np.column_stack([px[keep], py[keep], np.ones(int(keep.sum()))])
            fit, _, rank, _ = np.linalg.lstsq(a, pz[keep], rcond=None)
            if rank < 3:
                break
            coef = fit
            keep = keep & (np.abs(px * coef[0] + py * coef[1] + coef[2] - pz) <= residual)
        if coef is None:
            return float(np.median(pz)), 0.0, 0.0
        # z = ax + by + c: gradient along the heading (forward) and to the left.
        forward = coef[0] * math.cos(yaw) + coef[1] * math.sin(yaw)
        left = -coef[0] * math.sin(yaw) + coef[1] * math.cos(yaw)
        roll = max(-max_tilt, min(max_tilt, math.atan(left)))
        pitch = max(-max_tilt, min(max_tilt, -math.atan(forward)))   # ground rising ahead: nose up, negative pitch
        return float(coef[2]), roll, pitch


def _shifted(a, fill):
    """The eight neighbours of every cell (cells outside the array count as fill)."""
    p = np.pad(a, 1, constant_values=fill)
    n, m = p.shape
    return [p[1 + i:n - 1 + i, 1 + j:m - 1 + j] for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]


def dilate(mask, k):
    for _ in range(int(k)):
        mask = mask | np.logical_or.reduce(_shifted(mask, False))
    return mask


def erode(mask, k):
    for _ in range(int(k)):
        mask = mask & np.logical_and.reduce(_shifted(mask, True))
    return mask


def fill_from_neighbours(z, target, max_iter):
    """Cells of target without a height get the mean of their known neighbours, layer by layer."""
    z = z.copy()
    for _ in range(int(max_iter)):
        need = target & ~np.isfinite(z)
        if not need.any():
            break
        valid = np.isfinite(z)
        total = sum(_shifted(np.where(valid, z, 0.0).astype(np.float32), 0.0))
        count = sum(_shifted(valid.astype(np.float32), 0.0))
        now = need & (count > 0)
        if not now.any():
            break
        z[now] = total[now] / count[now]
    return z


def condition_map(grid, robot_xy=None, ground_z=None, tilt=(0.0, 0.0, 0.0), hole_cells=2, footprint_radius=1.5,
                  max_tilt=math.radians(20.0), anchor_ring=1.0, anchor_max=0.3):
    """Height map as ART needs it. ART counts a cell without a height as not traversable and keeps the feet a
    safety margin away from it, so a sparsely measured map has no free space at all.

      holes      cells without a height that are enclosed by measured cells (a closing of the measured set with
                 hole_cells cells: gaps up to 2 hole_cells cells wide) get the mean of their neighbours. The outer
                 edge of the measured region does not grow: unseen ground stays unknown.
      footprint  the LiDAR does not see the ground under the robot. Cells without a height within footprint_radius
                 of the robot lie on the plane the robot stands on: through ground_z under the body centre, tilted
                 as the body is (tilt = roll, pitch, yaw; limited to max_tilt). ground_z comes from the odometry
                 and the nominal sensor height; the plane is moved up or down (at most anchor_max) onto the
                 measured cells within footprint_radius + anchor_ring that lie near it, so that it joins them
                 without a step.

    Returns (z, counts, seen): seen is the map before the footprint was filled in (measured cells and holes)."""
    z = grid.z.astype(np.float32, copy=True)
    measured = np.isfinite(z)
    counts = {'cells': int(z.size), 'measured': int(measured.sum()), 'holes_filled': 0, 'footprint_filled': 0}
    if hole_cells > 0 and measured.any():
        k = int(hole_cells)
        closed = erode(dilate(np.pad(measured, k, constant_values=False), k), k)[k:-k, k:-k]
        holes = closed & ~measured
        if holes.any():
            z = fill_from_neighbours(z, holes, 2 * hole_cells + 1)
            counts['holes_filled'] = int((holes & np.isfinite(z)).sum())
    seen = z.copy()
    if robot_xy is not None and ground_z is not None and footprint_radius > 0 and math.isfinite(ground_z):
        xs, ys = grid.centres()
        dist = np.hypot(xs - robot_xy[0], ys - robot_xy[1])
        under = (dist <= footprint_radius) & ~np.isfinite(z)
        if under.any():
            roll = max(-max_tilt, min(max_tilt, tilt[0]))
            pitch = max(-max_tilt, min(max_tilt, tilt[1]))
            yaw = tilt[2]
            # Slope of the body plane along the heading and to the left, turned into the map axes.
            forward, left = -math.tan(pitch), math.tan(roll)
            gx = forward * math.cos(yaw) - left * math.sin(yaw)
            gy = forward * math.sin(yaw) + left * math.cos(yaw)
            plane = np.broadcast_to(ground_z + gx * (xs - robot_xy[0]) + gy * (ys - robot_xy[1]), z.shape)
            near = (dist <= footprint_radius + anchor_ring) & np.isfinite(z)
            offset = (z - plane)[near]
            offset = offset[np.abs(offset) <= anchor_max]
            shift = float(np.median(offset)) if offset.size >= 5 else 0.0
            z[under] = plane[under] + shift
            counts['footprint_filled'] = int(under.sum())
            counts['footprint_shift_m'] = round(shift, 3)
    counts['known'] = int(np.isfinite(z).sum())
    return z, counts, seen


def steepness(z, res, span_m=0.4):
    """Rise per metre of the ground at every cell: the difference between the 3 x 3 means span_m to either side of
    the cell, along both axes of the array (to one side only where the other is not known; 0 where neither is)."""
    k = max(1, int(round(span_m / res)))
    valid = np.isfinite(z)
    filled = np.where(valid, z, 0.0).astype(np.float32)
    total = sum(_shifted(filled, 0.0)) + filled
    count = sum(_shifted(valid.astype(np.float32), 0.0)) + valid
    mean = np.where(count >= 3, total / np.maximum(count, 1.0), np.nan)
    p = np.pad(mean, k, constant_values=np.nan)
    n, m = mean.shape

    def difference(ahead, behind):
        both = (ahead - behind) / (2.0 * k * res)
        one = np.where(np.isfinite(ahead), (ahead - mean) / (k * res), (mean - behind) / (k * res))
        d = np.where(np.isfinite(both), both, one)
        return np.where(np.isfinite(d), d, 0.0)
    return np.hypot(difference(p[2 * k:, k:k + m], p[:n, k:k + m]), difference(p[k:k + n, 2 * k:], p[k:k + n, :m]))


def slope_traversability(grid, max_slope_rad, span_m=0.4, robot=None, open_ahead_m=0.9, open_side_m=0.8, blocks=()):
    """ART's traversability layer (1: traversable, 0: not): ground steeper than max_slope_rad (0: no limit; ART
    itself has no limit on the slope a robot walks, only on what its torso and feet reach) and the discs of
    blocks (x, y, radius), places where the robot did not get on. robot (x, y, yaw): the rectangle the robot
    stands on, open_ahead_m to the front and the back and open_side_m to either side of the body centre, is
    always traversable. ART rejects a start pose whose feet are over a closed cell or within its safety margin of
    one ("invalid_start": 14 answers in the one Campus run in which only 0.6 m round the centre were kept open),
    so the rectangle is the reach of the feet plus that margin plus a cell. Without a yaw a disc of radius
    open_ahead_m. Returns (layer, number of cells that are not traversable)."""
    closed = np.zeros(grid.z.shape, dtype=bool)
    if max_slope_rad > 0.0:
        closed |= steepness(grid.z, grid.res, span_m) > math.tan(max_slope_rad)
    xs, ys = grid.centres()
    for x, y, radius in blocks:
        closed |= np.hypot(xs - x, ys - y) <= radius
    closed &= np.isfinite(grid.z)
    if robot is not None:
        dx, dy = xs - robot[0], ys - robot[1]
        if len(robot) > 2:
            c, s = math.cos(robot[2]), math.sin(robot[2])
            closed &= (np.abs(c * dx + s * dy) > open_ahead_m) | (np.abs(-s * dx + c * dy) > open_side_m)
        else:
            closed &= np.hypot(dx, dy) > open_ahead_m
    return np.where(closed, 0.0, 1.0).astype(np.float32), int(closed.sum())


class LiveObstacles:
    """SKID_ART_LIVE_OBSTACLES: what the present scans show on ground that the height map has as flat and free. ART
    plans on a height map that averages over all scans, so an object that comes onto ground seen many times (a teammate
    that stopped there) stays invisible in it: run Rws4K9, 662 s, a Scout 0.7 m high in the scan, 0.1 m high in the
    map, walked into.

    The scans (points in the map frame) of the last window_s are compared with the map: a cell is occupied when at
    least min_points of them stand height_m to top_m above it (higher: a ceiling the robot walks under) and the map is
    flat there (its 3 x 3 cells within flat_m; a wall or a rock the map has is left to ART). It is free again when the
    scans show its ground. Out of view (the LiDAR looks forward only) it stays occupied for hold_s if the object stood
    there, so that the robot can walk round it, and is given up at once if not: a teammate that walks past must not
    leave its trail closed (run TYalFX, 473 to 489 s: up to 65 cells behind a Scout that had driven on).
    An object stood if most of its cells of now (0.6 of those within object_m) were occupied still_s ago too: nearly
    all of them if it stands, less than half of a Scout 0.9 m long that drives at 0.3 m/s.

    The terrain analysis' cloud is not used: it keeps points for 30 s, and in the first minute of a run, while the
    odometry frame is still being levelled, the old floor stands up to 0.45 m above the new one in it (run LbogGA,
    48 s), as high as most of a Scout."""

    def __init__(self, height_m=0.25, flat_m=0.3, reach_m=4.0, window_s=1.0, hold_s=10.0, min_points=5,
                 half_length=0.6, half_width=0.35, top_m=1.2, still_s=2.0,
                 object_m=0.8, own_half_length=None, own_half_width=None):
        self.height, self.flat, self.reach, self.window, self.hold = height_m, flat_m, reach_m, window_s, hold_s
        self.min_points, self.half_length, self.half_width, self.top = min_points, half_length, half_width, top_m
        # The body whose own points are left out of the scans. None: the box that way_blocked keeps clear on a path. That box
        # reaches over the walking legs; a wall inside it, 0.45 to 0.60 m ahead of the ANYmal D, was taken for the robot (run
        # 17OF6Y, 477 s: 97 % of the scan deleted, the stop taken back, the robot walked into the wall).
        self.own_half_length = half_length if own_half_length is None else own_half_length
        self.own_half_width = half_width if own_half_width is None else own_half_width
        self.still, self.object = still_s, object_m
        self.scans = []             # (time, points N x 3)
        self.cells = {}             # (i, j) counted from the map frame's origin -> [since, last seen, x, y, stood, keep_s]

    def own(self, x, y, pose):
        """Under the body at pose (x, y, yaw)."""
        dx, dy, c, s = x - pose[0], y - pose[1], math.cos(pose[2]), math.sin(pose[2])
        return (np.abs(c * dx + s * dy) <= self.own_half_length) & (np.abs(-s * dx + c * dy) <= self.own_half_width)

    def add(self, t, points, pose):
        """One scan, taken from the body pose (x, y, yaw)."""
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        near = np.hypot(points[:, 0] - pose[0], points[:, 1] - pose[1]) <= self.reach
        points = points[near]
        self.scans = [s for s in self.scans if 0.0 <= t - s[0] <= self.window]
        self.scans.append((t, points[~self.own(points[:, 0], points[:, 1], pose)]))

    def update(self, t, grid):
        """Compares the scans with the map (Grid); returns the occupied cells."""
        self.scans = [s for s in self.scans if 0.0 <= t - s[0] <= self.window]
        base = int(round(grid.x0 / grid.res)), int(round(grid.y0 / grid.res))
        if self.scans:
            points = np.concatenate([s[1] for s in self.scans])
            times = np.concatenate([np.full(len(s[1]), s[0]) for s in self.scans])
            i = np.floor((points[:, 0] - grid.x0) / grid.res).astype(int)
            j = np.floor((points[:, 1] - grid.y0) / grid.res).astype(int)
            inside = (i >= 0) & (i < grid.nx) & (j >= 0) & (j < grid.ny)
            i, j, z, times = i[inside], j[inside], points[inside, 2], times[inside]
            with np.errstate(invalid='ignore'):
                over = z - grid.z[i, j]
                high, low = (over > self.height) & (over < self.top), over <= self.height
            seen = np.bincount((i * grid.ny + j)[low], minlength=grid.nx * grid.ny).reshape(grid.z.shape)
            above = np.bincount((i * grid.ny + j)[high], minlength=grid.nx * grid.ny).reshape(grid.z.shape)
            last = np.full(grid.z.shape, -np.inf)       # the newest scan with a point of the object in the cell
            np.maximum.at(last, (i[high], j[high]), times[high])
            for a, b in zip(*np.nonzero((seen >= self.min_points) & (above == 0) & np.isfinite(grid.z))):
                self.cells.pop((base[0] + int(a), base[1] + int(b)), None)
            for a, b in zip(*np.nonzero(above >= self.min_points)):
                near = grid.z[max(a - 1, 0):a + 2, max(b - 1, 0):b + 2]
                near = near[np.isfinite(near)]
                if float(near.max() - near.min()) < self.flat:
                    key = base[0] + int(a), base[1] + int(b)
                    known = self.cells.get(key)
                    since = known[0] if known is not None and last[a, b] - known[1] <= self.window else last[a, b]
                    self.cells[key] = [since, last[a, b], grid.x0 + (a + 0.5) * grid.res,
                                       grid.y0 + (b + 0.5) * grid.res, False, known[5] if known is not None else 0.0]
            newest = max((v[1] for v in self.cells.values()), default=t)
            now = [v for v in self.cells.values() if newest - v[1] <= 0.3]       # not where it was within window_s
            at = np.array([v[2:4] for v in now], dtype=float).reshape(-1, 2)
            old = np.array([v[1] - v[0] >= self.still for v in now], dtype=bool)
            for v in now:
                v[4] = bool(old[np.hypot(at[:, 0] - v[2], at[:, 1] - v[3]) <= self.object].mean() > 0.6)
        self.cells = {k: v for k, v in self.cells.items()
                      if 0.0 <= t - v[1] <= max(self.hold if v[4] else self.window, v[5])}
        return self.places()

    def keep(self, at, radius, keep_s):
        """What stands within radius of the place at (x, y) that stopped the robot stays occupied for keep_s after it was last
        seen, also if it was in view for a moment only; as before it is free again when the scans show its ground."""
        for v in self.cells.values():
            if _dist(at, v[2:4]) <= radius:
                v[5] = keep_s

    def places(self):
        """Centres (x, y) of the occupied cells, N x 2."""
        return np.array([v[2:4] for v in self.cells.values()], dtype=float).reshape(-1, 2)


def way_blocked(points, pose, places, ahead_m, half_length, half_width, min_cells=2):
    """The place (x, y) on the next ahead_m of a path (map frame), followed from pose (x, y, yaw), where at least
    min_cells occupied cells (LiveObstacles.places) lie inside the body, or None. Cells the body moves away from do not
    count: a robot that stands close to something may leave."""
    if len(places) < min_cells:
        return None
    follow, _, _ = follower_path(points, pose, ahead_m, 0.1)
    if len(follow) < 2:
        return None
    c, s = math.cos(pose[2]), math.sin(pose[2])
    way = [(pose[0] + c * x - s * y, pose[1] + s * x + c * y) for x, y in follow]
    now = np.hypot(places[:, 0] - pose[0], places[:, 1] - pose[1])
    for (x0, y0), (x1, y1) in zip(way[:-1], way[1:]):
        if math.hypot(x1 - x0, y1 - y0) < 1e-6:
            continue
        yaw = math.atan2(y1 - y0, x1 - x0)
        dx, dy = places[:, 0] - x1, places[:, 1] - y1
        along, side = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
        hit = (np.abs(along) <= half_length) & (np.abs(side) <= half_width) & (np.hypot(dx, dy) < now - 0.02)
        if int(hit.sum()) >= min_cells:
            return (float(np.median(places[hit, 0])), float(np.median(places[hit, 1])))
    return None


class PathView:
    """SKID_ART_LOOK_FIRST, for a LiDAR that looks forward only: a path is walked on only as far as the LiDAR has looked along
    it since there is a path there. Where it has not, the robot stands and turns its body until it has.

    The path has a place to be seen every step_m, from side_from_m on also side_m to either side. A place is seen when at
    least min_points returns of one scan, within cone_deg of the line from the LiDAR to it, come from behind it (the beams went
    through the space over the path there), in min_scans scans (one is enough while the robot walks). The line ends body_m
    above the ground, or higher where that is under the LiDAR's field of view (low_deg below the horizontal). No return at all is not "free": a wall
    nearer than the LiDAR's shortest range gives none (run 17OF6Y, 495 s). Places of a new path within keep_m of where the LiDAR
    did look stay seen, for hold_s after the last look. Scans whose beams end before a place take it back, one by one.

    Nearer to the robot than near_m nothing can be seen (the body and the LiDAR's place), also where a path comes back past it. The robot starts to walk when it has seen start_m
    of the way and stops with stop_m left. A place it faces for wait_s and still does not see is hidden: with stop_m seen it
    walks that far and looks again from there, else the path is given up (blocked)."""

    def __init__(self, sensor_height, sensor_x=0.25, near_m=0.6, start_m=1.4, stop_m=1.0, ahead_m=4.0, step_m=0.2, side_m=0.25,
                 side_from_m=0.9, body_m=0.4, cone_deg=2.5, low_deg=30.0, view_low_deg=36.0, short_m=0.05, min_points=3, min_scans=3, keep_m=0.3,
                 hold_s=10.0, wait_s=2.0, turn_s=25.0, align_rad=0.1):
        self.sensor_height, self.sensor_x = sensor_height, sensor_x
        self.near, self.start, self.stop, self.ahead, self.step = near_m, start_m, stop_m, ahead_m, step_m
        self.side, self.side_from, self.body = side_m, side_from_m, body_m
        self.cone, self.short = math.cos(math.radians(cone_deg)), short_m
        self.low_deg, self.view_low_deg = low_deg, view_low_deg     # the lines go down at most so far; the field of view itself
        self.min_points, self.min_scans, self.keep = int(min_points), int(min_scans), keep_m
        self.hold, self.wait, self.turn, self.align = hold_s, wait_s, turn_s, align_rad
        self.path = np.zeros((0, 2))
        self.arc = np.zeros(0)                      # of the places along the path
        self.places = np.zeros((0, 3, 2))           # on the path, to its left, to its right
        self.looked = np.zeros((0, 3, 2))           # where the LiDAR looked for each of them: there, or near it for the path before
        self.scans, self.last = np.zeros((0, 3), int), np.zeros((0, 3))
        self.returns = np.zeros((0, 3, 2), int)     # of the newest scan: from the place or behind it, from before it
        self.before = np.full((0, 3), np.inf)       # ... and how far from the LiDAR the latter are
        self.walking = self.short_way = False
        self.at = self.since = self.turning_since = None    # the place it looks for; when it faced it, when it began to turn

    def set_path(self, t, points):
        """A new path (map frame)."""
        old, scans, last = self.looked.reshape(-1, 2), self.scans.ravel(), self.last.ravel()
        self.path = path = polyline(points)
        length = path_length(path)
        self.arc = np.append(np.arange(0.0, length, self.step), length) if len(path) > 1 else np.zeros(0)
        cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))]) if len(path) > 1 else np.zeros(len(path))
        at = lambda s: np.stack([np.interp(s, cum, path[:, 0]), np.interp(s, cum, path[:, 1])], axis=-1)
        n = len(self.arc)
        self.places = self.looked = np.zeros((n, 3, 2))
        self.scans, self.last = np.zeros((n, 3), int), np.full((n, 3), -np.inf)
        self.returns, self.before = np.zeros((n, 3, 2), int), np.full((n, 3), np.inf)
        if not n:
            return
        here = at(self.arc)
        along = at(np.minimum(self.arc + 0.2, length)) - at(np.maximum(self.arc - 0.2, 0.0))
        along = along / np.maximum(np.hypot(*along.T), 1e-9)[:, None]
        left = np.stack([-along[:, 1], along[:, 0]], axis=-1)
        self.places = np.stack([here, here + self.side * left, here - self.side * left], axis=1)
        self.looked = self.places.copy()
        good = np.nonzero(scans > 0)[0] if len(old) else []
        if len(good):
            new = self.places.reshape(-1, 2)
            far = np.hypot(new[:, None, 0] - old[None, good, 0], new[:, None, 1] - old[None, good, 1])
            k = far.argmin(axis=1)
            same = far[np.arange(len(new)), k] <= self.keep
            self.scans = np.where(same, scans[good][k], 0).reshape(n, 3)
            self.last = np.where(same, last[good][k], -np.inf).reshape(n, 3)
            self.looked = np.where(same[:, None], old[good][k], new).reshape(n, 3, 2)

    def pause(self):
        """The robot is held or has no path: the times of a look start anew after it, and so does the walk."""
        self.at = self.since = self.turning_since = None
        self.walking = self.short_way = False

    def scan(self, t, sensor, points, grid=None, pitch=0.0):
        """One scan (N x 3, map frame) taken from sensor (x, y, z). grid: the height map (Grid). pitch: of the body, nose down
        positive: on a rise the field of view ends less far below the horizontal."""
        if not len(self.arc):
            return
        self.returns[:], self.before[:] = 0, np.inf
        sx, sy, sz = sensor
        flat = self.places.reshape(-1, 2)
        d = np.hypot(flat[:, 0] - sx, flat[:, 1] - sy)
        use = np.nonzero((d <= self.ahead + 1.0) & (d > 0.05))[0]
        rays = np.asarray(points, dtype=np.float32).reshape(-1, 3) - np.array(sensor, np.float32)
        r = np.sqrt((rays * rays).sum(axis=1))
        ok = np.isfinite(r) & (r > 0.05)
        rays, r = rays[ok] / r[ok, None], r[ok]
        if not len(use) or not len(r):
            return
        flat, d = flat[use], d[use]
        level = sz - self.sensor_height
        ground = np.full(len(flat), np.nan)
        if grid is not None:
            i = np.floor((flat[:, 0] - grid.x0) / grid.res).astype(int)
            j = np.floor((flat[:, 1] - grid.y0) / grid.res).astype(int)
            inside = (i >= 0) & (i < grid.nx) & (j >= 0) & (j < grid.ny)
            ground[inside] = grid.z[i[inside], j[inside]]
        ground = np.where(np.isfinite(ground), ground, level)
        ground = np.clip(ground, level - 0.2 - 0.5 * d, level + 0.2 + 0.5 * d)      # a cell of a wall is not the ground
        low = math.tan(math.radians(max(5.0, min(self.low_deg, self.view_low_deg + math.degrees(pitch)))))
        up = np.maximum(ground + self.body - sz, -low * d)
        way = np.sqrt(d * d + up * up)
        to = np.stack([flat[:, 0] - sx, flat[:, 1] - sy, up], axis=-1) / way[:, None]
        near_line = to.astype(np.float32) @ rays.T >= self.cone
        behind = r[None, :] >= (way - self.short)[:, None]
        through, ahead_of = (near_line & behind).sum(axis=1), (near_line & ~behind).sum(axis=1)
        cut = np.where(near_line & ~behind, r[None, :], np.inf).min(axis=1) * d / way
        seen = (through >= self.min_points) & (through > ahead_of)
        a, b = np.unravel_index(use, self.scans.shape)
        self.returns[a, b, 0], self.returns[a, b, 1], self.before[a, b] = through, ahead_of, cut
        a, b = a[seen], b[seen]
        self.scans[a, b] = np.where(t - self.last[a, b] <= self.hold, self.scans[a, b], 0) + 1
        self.last[a, b] = t
        self.looked[a, b] = self.places[a, b]
        a, b = np.unravel_index(use[(ahead_of >= self.min_points) & (ahead_of >= through)], self.scans.shape)
        self.scans[a, b] = np.maximum(np.minimum(self.scans[a, b], self.min_scans) - 1, 0)

    def seen(self, t, robot):
        """(metres of path from the robot's place to the first place not seen, its index (place along the path, 0 on it / 1 left /
        2 right)), or (all that is left, None)."""
        rest, _ = trim_to_robot(self.path, robot)
        left = path_length(rest)
        ahead = self.arc - (float(self.arc[-1]) - left)
        good = (self.scans >= (1 if self.walking else self.min_scans)) & (t - self.last <= self.hold)
        good[ahead < self.side_from, 1:] = True
        apart = np.hypot(self.places[:, 0, 0] - robot[0], self.places[:, 0, 1] - robot[1]) >= self.near - 0.05
        missing = np.nonzero(~good.all(axis=1) & (ahead >= self.near) & apart & (ahead <= self.ahead))[0]
        return (left, None) if not len(missing) else (float(ahead[missing[0]]), (int(missing[0]), int(np.argmin(good[missing[0]]))))

    def decide(self, t, pose):
        """What the robot does now, pose = (x, y, yaw): ('walk', metres of path it may walk on), ('turn', bearing) = stand and
        turn there, ('wait', None) = stand and look, ('blocked', (x, y), why) = this path cannot be looked at."""
        if len(self.path) < 2:
            return ('wait', None)
        free, i = self.seen(t, pose)
        if i is None:
            self.walking, self.short_way, self.at, self.since, self.turning_since = True, False, None, None, None
            return ('walk', free)
        if free >= self.start:
            self.short_way = False
        if free >= (self.stop if self.walking or self.short_way else self.start) - 1e-6:
            self.walking, self.at, self.since, self.turning_since = True, None, None, None
            return ('walk', free - self.step)
        self.walking = False
        x, y = self.places[i]
        if self.at is None or _dist(self.at, (x, y)) > 0.5:
            self.at, self.since, self.turning_since = (x, y), None, None
        bearing = math.atan2(y - pose[1], x - pose[0]) - pose[2]
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        if abs(bearing) > (self.align if self.since is None else 2.0 * self.align):
            self.since = None
            self.turning_since = t if self.turning_since is None else self.turning_since
            if t - self.turning_since <= self.turn:
                return ('turn', bearing)
            why = 'no_turn'
        else:
            self.turning_since = None
            self.since = t if self.since is None else self.since
            if t - self.since < self.wait:
                return ('wait', None)
            if free >= self.stop - 1e-6:
                self.short_way = self.walking = True
                return ('walk', free - self.step)
            why = 'hidden' if self.returns[i].sum() >= self.min_points else 'blind'
        self.since = self.turning_since = None
        reach = _dist((x, y), pose)
        near = min(reach, self.sensor_x + float(self.before[i])) if why == 'hidden' else reach
        return ('blocked', (pose[0] + (x - pose[0]) * near / reach, pose[1] + (y - pose[1]) * near / reach), why)


def look_aim(bearing, sign=0.0, over=0.35):
    """The direction handed to the path follower so that it turns on past `bearing` (body frame) and does not start to walk
    (it walks once the error is under its dirDiffThre, 0.25): the adapter ends the turn itself. A turn that has begun keeps its
    side (sign) while the bearing is behind the robot."""
    side = sign if sign and abs(bearing) > math.radians(150.0) else (1.0 if bearing >= 0.0 else -1.0)
    turn = abs(bearing) if side * bearing >= 0.0 else 2.0 * math.pi - abs(bearing)
    return side * min(turn + over, math.radians(175.0)), side


def footprint_tilt(grid, x, y, yaw, half_length, half_width, patch):
    """What the ground asks of a robot standing at (x, y) heading yaw: roll and pitch (rad; roll positive: the
    right side is lower, pitch positive: the front is lower) of the plane through the ground under the four feet,
    which stand half_length to the front and the back and half_width to either side of the centre. The ground
    under a foot is the mean height of the known cells within patch of it. None if a foot has no known cell."""
    c, s = math.cos(yaw), math.sin(yaw)
    xs, ys = grid.centres()
    h = []
    k = int(math.ceil(patch / grid.res)) + 1
    for fx, fy in ((half_length, half_width), (half_length, -half_width), (-half_length, half_width),
                   (-half_length, -half_width)):
        px, py = x + fx * c - fy * s, y + fx * s + fy * c
        i, j = int(math.floor((px - grid.x0) / grid.res)), int(math.floor((py - grid.y0) / grid.res))
        a0, a1, b0, b1 = max(i - k, 0), min(i + k + 1, grid.nx), max(j - k, 0), min(j + k + 1, grid.ny)
        if a0 >= a1 or b0 >= b1:
            return None
        z = grid.z[a0:a1, b0:b1]
        near = (np.hypot(xs[a0:a1] - px, ys[:, b0:b1] - py) <= patch + 0.5 * grid.res) & np.isfinite(z)
        if not near.any():
            return None
        h.append(float(z[near].mean()))
    lf, rf, lh, rh = h
    return (math.atan2(0.5 * (lf + lh) - 0.5 * (rf + rh), 2.0 * half_width),
            math.atan2(0.5 * (lh + rh) - 0.5 * (lf + rf), 2.0 * half_length))


def path_cross_slope(grid, path, robot, cfg, step_m=0.2):
    """What the ground asks of the robot on a path: a dict with roll (rad, the steepest cross slope; None if no
    pose could be checked) and roll_at (x, y, heading) where it is, climb (rad, the steepest rise ahead, 0 or more)
    and climb_at, and unknown (x, y, heading) of the first pose with a foot over ground nobody has seen, or None.
    The poses are those of the path every step_m between footprint_skip_m and footprint_check_m from the robot,
    each heading along the path. Measured for the simulated ANYmal C (CHAMP trot) on Campus: the falls began on
    ground that asks 4 to 9 degrees of roll of the footprint (below 4 degrees one fall in 1679 m, above four in
    84 m); on ground rising 6 degrees and more ahead it advances at 0.06 to 0.08 m/s instead of 0.34."""
    pts = resample(trim_to_robot(path, robot)[0], step_m, cfg.footprint_check_m)
    out = dict(roll=None, roll_at=None, climb=None, climb_at=None, unknown=None)
    travelled = 0.0
    for n in range(len(pts)):
        if n > 0:
            travelled += float(np.hypot(*(pts[n] - pts[n - 1])))
        if travelled < cfg.footprint_skip_m:
            continue
        a, b = pts[max(n - 1, 0)], pts[min(n + 1, len(pts) - 1)]
        if float(np.hypot(*(b - a))) < 1e-6:
            continue
        pose = (float(pts[n][0]), float(pts[n][1]), math.atan2(b[1] - a[1], b[0] - a[0]))
        tilt = footprint_tilt(grid, pose[0], pose[1], pose[2], cfg.footprint_half_length_m,
                              cfg.footprint_half_width_m, cfg.footprint_patch_m)
        if tilt is None:
            if out['unknown'] is None:
                out['unknown'] = pose
            continue
        if out['roll'] is None or abs(tilt[0]) > abs(out['roll']):
            out['roll'], out['roll_at'] = tilt[0], pose
        if out['climb'] is None or -tilt[1] > out['climb']:
            out['climb'], out['climb_at'] = max(0.0, -tilt[1]), pose
    return out


# ------------------------------------------------------------------------------------------------- geometry
def clip_to_window(robot, goal, grid, margin):
    """The goal, or the point where the straight line from the robot to it leaves the map window shrunk by
    margin. Returns ((x, y), clipped)."""
    lo_x, hi_x = grid.x0 + margin, grid.x0 + grid.nx * grid.res - margin
    lo_y, hi_y = grid.y0 + margin, grid.y0 + grid.ny * grid.res - margin
    gx, gy = goal[0], goal[1]
    if lo_x <= gx <= hi_x and lo_y <= gy <= hi_y:
        return (gx, gy), False
    rx = min(max(robot[0], lo_x), hi_x)
    ry = min(max(robot[1], lo_y), hi_y)
    t = 1.0
    dx, dy = gx - rx, gy - ry
    if dx > 0:
        t = min(t, (hi_x - rx) / dx)
    elif dx < 0:
        t = min(t, (lo_x - rx) / dx)
    if dy > 0:
        t = min(t, (hi_y - ry) / dy)
    elif dy < 0:
        t = min(t, (lo_y - ry) / dy)
    t = max(0.0, t)
    return (rx + t * dx, ry + t * dy), True


def target_back(robot, goal, back):
    """The point back metres short of the goal on the straight line from the robot; None if that is at or behind
    the robot."""
    d = math.hypot(goal[0] - robot[0], goal[1] - robot[1])
    if back <= 0.0:
        return (goal[0], goal[1])
    if back >= d:
        return None
    f = back / d
    return (goal[0] + (robot[0] - goal[0]) * f, goal[1] + (robot[1] - goal[1]) * f)


def polyline(points):
    """N x 2 array without repeated or non-finite points."""
    out = []
    for p in points:
        x, y = float(p[0]), float(p[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if out and math.hypot(x - out[-1][0], y - out[-1][1]) < 1e-6:
            continue
        out.append((x, y))
    return np.array(out, np.float64).reshape(-1, 2)


def path_length(path):
    return float(np.hypot(*np.diff(path, axis=0).T).sum()) if len(path) > 1 else 0.0


def trim_to_robot(path, robot):
    """The path from the point on it nearest to the robot. Returns (path, distance of the robot from the path)."""
    if len(path) < 2:
        d = math.hypot(path[0][0] - robot[0], path[0][1] - robot[1]) if len(path) else float('inf')
        return path, d
    a, b = path[:-1], path[1:]
    ab = b - a
    t = ((robot[0] - a[:, 0]) * ab[:, 0] + (robot[1] - a[:, 1]) * ab[:, 1]) / np.maximum((ab ** 2).sum(axis=1), 1e-12)
    t = np.clip(t, 0.0, 1.0)
    proj = a + ab * t[:, None]
    dist = np.hypot(proj[:, 0] - robot[0], proj[:, 1] - robot[1])
    k = int(np.argmin(dist))
    return polyline([proj[k]] + [p for p in path[k + 1:]]), float(dist[k])


def resample(path, step, max_length):
    """Points every step metres along the path up to max_length; the last point is the path end or the cut."""
    if len(path) < 2:
        return path
    seg = np.hypot(*np.diff(path, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    end = min(float(cum[-1]), float(max_length))
    s = np.arange(0.0, end, step)
    if not len(s) or end - s[-1] > 1e-6:
        s = np.append(s, end)
    return np.column_stack([np.interp(s, cum, path[:, 0]), np.interp(s, cum, path[:, 1])])


def to_vehicle(points, x, y, yaw):
    """Map frame -> the frame of the path follower: origin at the body centre, x ahead."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = points[:, 0] - x, points[:, 1] - y
    return np.column_stack([c * dx + s * dy, -s * dx + c * dy])


def follower_path(path_map, pose, cut_m, step_m):
    """ART path (map frame, from where the robot was when planning started) -> the path the AEDE follower takes:
    from the robot's place on it, at most cut_m long, points every step_m, in the body frame at pose
    (x, y, yaw). Returns (points N x 2, metres of path left, distance of the robot from the path)."""
    path = polyline(path_map)
    if len(path) < 2:
        return np.zeros((0, 2)), 0.0, float('inf')
    rest, off = trim_to_robot(path, pose)
    left = path_length(rest)
    if left < 1e-3:
        return np.zeros((0, 2)), 0.0, off
    return to_vehicle(resample(rest, step_m, cut_m), pose[0], pose[1], pose[2]), left, off


def path_bearing(points, lookahead=0.5):
    """Direction (rad, body frame) of the first point of a follower path at least lookahead from the robot: where
    the AEDE path follower turns to. None for an empty path."""
    for x, y in points:
        if math.hypot(x, y) >= lookahead:
            return math.atan2(y, x)
    if len(points):
        x, y = points[-1]
        return math.atan2(y, x) if math.hypot(x, y) > 1e-3 else None
    return None


def look_band(start_rad, stop_rad, dir_diff_rad):
    """SKID_ANYMAL_NAV_FIX: (look_start_rad, look_stop_rad) with the stop at or above the path follower's dirDiffThre
    (the reason in Config: the turn must end before the follower would walk; ANYmal C dirDiffThre is 0.25, the
    stop 0.2). The band between start and stop is kept."""
    if dir_diff_rad is None or stop_rad >= dir_diff_rad:
        return start_rad, stop_rad
    return max(start_rad, dir_diff_rad + (start_rad - stop_rad)), dir_diff_rad


def opposite_turn(old_bearing, new_bearing, behind=math.radians(100.0), turning=math.radians(45.0)):
    """True if the robot is turning round towards the path it follows (old_bearing) and a new path leads behind it
    on the other side. Successive ART paths differ a little; switching between two that start behind the robot
    on different sides would turn it left and right for ever, so the old path is kept until the new one agrees."""
    if old_bearing is None or new_bearing is None:
        return False
    return abs(new_bearing) > behind and abs(old_bearing) > turning and old_bearing * new_bearing < 0.0


def path_deviation(new, old, ahead_m):
    """How far the first ahead_m of the path new lies from the path old: the largest distance of one of its points
    from old (both N x 2 in one frame, both from the robot's place). Where new goes on beyond the end of old the
    distance to that end counts, so a path that is used up is not the same as one that leads further."""
    new, old = np.asarray(new, dtype=float).reshape(-1, 2), np.asarray(old, dtype=float).reshape(-1, 2)
    if len(new) < 1 or len(old) < 2:
        return float('inf')
    arc = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(new, axis=0).T)))) if len(new) > 1 else np.zeros(1)
    pts = new[arc <= ahead_m + 1e-9]
    a, b = old[:-1], old[1:]
    ab = b - a
    den = np.maximum((ab * ab).sum(axis=1), 1e-12)
    worst = 0.0
    for p in pts:
        u = np.clip(((p - a) * ab).sum(axis=1) / den, 0.0, 1.0)
        d = np.hypot(*(a + ab * u[:, None] - p).T).min()
        worst = max(worst, float(d))
    return worst


def look_path(bearing, length_m):
    """Two poses in the body frame that make the AEDE path follower turn to bearing and stay: it turns in place
    until the direction error is below its dirDiffThre and translates only while the path's end is farther than
    its stopDisThre (0.2 m), so with length_m 0.3 the robot can move forward 0.1 m at most."""
    return [(0.0, 0.0), (length_m * math.cos(bearing), length_m * math.sin(bearing))]


# ------------------------------------------------------------------------------------------------ room to turn
class TurnRoom:
    """SKID_ART_TURN_ROOM: whether the walking legs keep clear of what stands beside the robot while it turns in place.

    The box of the walking legs (front, back, half_width from the body centre) is swept over the turn in the map of measured
    cells. A cell stands out when it is more than high_m above or below the plane the robot stands on (a wall, a fence, a
    drop), or when the live scans show something there. A turn is refused when at least min_cells such cells (one: the map is a mean over many scans, and a post is one cell) come deeper
    into the box than they were where the first turn in this place began (0 for those outside it) by more than tol, a quarter of a map cell: as much
    as the body sways and the odometry wavers in a turn. A robot that already touches a fence may so turn away from it.
    Cells never measured do not refuse a turn: a LiDAR that looks forward only has never seen much of the ground beside and
    behind the robot, and the robot must be able to look. They are counted (unseen) for the log.

    The shorter way round is tried first, then the other. If neither is free, a short piece straight ahead is allowed when
    the box, pushed ahead_m forward, meets nothing and every cell it gets to has been measured; the turn is tried again there,
    at most pieces times within 1.5 m (about the length of the legs' box: enough to get past the end of a fence). The path follower does not walk backwards or sideways (twoWayDrive is off for a
    LiDAR that looks forward only), so a step back is not possible here. Else there is no room ('none')."""

    def __init__(self, front, back, half_width, res=0.2, high_m=0.25, min_cells=1, ahead_m=0.4, pieces=3, step_deg=5.0):
        self.front, self.back, self.half_width = front, back, half_width
        self.high, self.min_cells, self.ahead, self.pieces = high_m, int(min_cells), ahead_m, int(pieces)
        self.tol, self.step = 0.25 * res, math.radians(step_deg)
        self.reach = math.hypot(max(front, back), half_width)
        self.start = None           # pose where the first turn in this place began
        self.side = 0.0             # the side of the present turn (0: none)
        self.walked = []            # places from which a piece ahead was allowed
        self.ahead_from = None

    def end(self):
        """The robot does not turn now. Where its turns began is kept until it has moved 0.2 m (decide): several turns one after
        another in one place must not each come a little deeper."""
        self.side = 0.0

    def around(self, grid, pose, live=()):
        """(cells that stand out N x 2, cells never measured M x 2) near the robot; (None, None) without ground to compare with."""
        far = self.reach + self.ahead + grid.res
        ground, roll, pitch = grid.ground_pose(pose[0], pose[1], 0.0, 1.0)     # heading 0: the gradient along x and y
        if not math.isfinite(ground):
            return None, None
        i, j = int(math.floor((pose[0] - grid.x0) / grid.res)), int(math.floor((pose[1] - grid.y0) / grid.res))
        k = int(math.ceil(far / grid.res))
        a0, a1, b0, b1 = max(i - k, 0), min(i + k + 1, grid.nx), max(j - k, 0), min(j + k + 1, grid.ny)
        if a0 >= a1 or b0 >= b1:
            return None, None
        x = np.repeat(grid.x0 + (np.arange(a0, a1) + 0.5) * grid.res, b1 - b0)
        y = np.tile(grid.y0 + (np.arange(b0, b1) + 0.5) * grid.res, a1 - a0)
        z = grid.z[a0:a1, b0:b1].ravel()
        off = z - (ground - math.tan(pitch) * (x - pose[0]) + math.tan(roll) * (y - pose[1]))
        cells = np.column_stack([x, y])
        high = cells[np.isfinite(z) & (np.abs(np.where(np.isfinite(z), off, 0.0)) > self.high)]
        live = np.asarray(live, dtype=float).reshape(-1, 2)
        live = live[np.hypot(live[:, 0] - pose[0], live[:, 1] - pose[1]) <= far]
        return np.vstack([high, live]), cells[~np.isfinite(z)]

    def depth(self, cells, pose):
        """How deep each cell lies inside the box at the pose (x, y, yaw); 0 outside."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = cells[:, 0] - pose[0], cells[:, 1] - pose[1]
        a, b = c * dx + s * dy, c * dy - s * dx
        return np.maximum(np.minimum(np.minimum(self.front - a, self.back + a), self.half_width - np.abs(b)), 0.0)

    def sweep(self, cells, pose, turn):
        """The largest depth of each cell over a turn (rad, signed) in place."""
        n = max(1, int(math.ceil(abs(turn) / self.step)))
        out = np.zeros(len(cells))
        for k in range(n + 1):
            out = np.maximum(out, self.depth(cells, (pose[0], pose[1], pose[2] + turn * k / n)))
        return out

    def meets(self, cells, before, most):
        return int((most - before > self.tol).sum()) >= self.min_cells

    def decide(self, pose, turn, grid, live=()):
        """turn: what is asked for (rad, signed, the shorter way). Returns (what, side, log): 'turn' = as asked, 'round' = to the
        side given (+1 left), the longer way, 'ahead' = a short piece straight on, 'none' = no room."""
        if grid is None:
            return 'turn', math.copysign(1.0, turn), dict(room='no_map')
        cells, unseen = self.around(grid, pose, live)
        if cells is None:
            return 'turn', math.copysign(1.0, turn), dict(room='no_ground')
        if self.start is None or _dist(self.start, pose) > 0.2:
            self.start, self.side = (pose[0], pose[1], pose[2]), 0.0
        before = self.depth(cells, self.start)
        shorter = math.copysign(1.0, turn)
        if self.side != shorter and abs(turn) < 0.5:
            self.side = 0.0        # just past where it should look: back the short way, not round once more
        sides = (shorter, -shorter) if self.side == 0.0 or self.side == shorter else (self.side, -self.side)
        for side in sides:         # a turn that has begun goes on to its side while that is free
            way = side * (abs(turn) if side == shorter else 2.0 * math.pi - abs(turn))
            if not self.meets(cells, before, self.sweep(cells, pose, way)):
                self.side = side
                n = int((self.sweep(unseen, pose, way) > 0.0).sum()) if len(unseen) else 0
                return 'turn' if side == shorter else 'round', side, dict(unseen=n, touching=int((before > 0.0).sum()))
        self.side = 0.0
        c, s = math.cos(pose[2]), math.sin(pose[2])
        here = self.depth(cells, pose)
        steps = [(pose[0] + d * c, pose[1] + d * s, pose[2]) for d in np.linspace(0.1, self.ahead, 4)]
        ahead = np.max([self.depth(cells, q) for q in steps], axis=0) if len(cells) else here
        blind = sum(1 for q in unseen if any(self.depth(q[None], p)[0] > 0.0 for p in steps) and self.depth(q[None], pose)[0] <= 0.0)
        if self.ahead_from is not None and _dist(self.ahead_from, pose) < self.ahead - 0.1:
            tried = False          # still on the piece allowed before
        else:
            tried = sum(1 for q in self.walked if _dist(q, pose) <= 1.5) >= self.pieces
        log = dict(cells=int((self.sweep(cells, pose, turn) - before > self.tol).sum()), unseen_ahead=int(blind))
        if not tried and not blind and not self.meets(cells, here, ahead):
            if self.ahead_from is None or _dist(self.ahead_from, pose) >= self.ahead - 0.1:
                self.ahead_from = (pose[0], pose[1])
                self.walked = (self.walked + [self.ahead_from])[-20:]
            return 'ahead', shorter, log
        return 'none', shorter, log


def side_aim(turn, side, over=0.35):
    """The direction handed to the path follower so that it turns to the given side (+1 left) until turn (rad, signed, the
    shorter way) is reached: at most 175 deg away, so that it does not take the other side."""
    rest = abs(turn) if side * turn >= 0.0 else 2.0 * math.pi - abs(turn)
    return side * min(rest + over, math.radians(175.0))


# ------------------------------------------------------------------------------------------------ keep the way
def planner_margin(foot_y, reach_y, close_m):
    """How far (m) to the side of a new path ART itself keeps the marks of LiveObstacles, from its own parameters robot/feet and the
    radius close_m that is closed for it round each mark: a foot stands foot_y beside the middle and needs open ground somewhere in
    a box reach_y wide, so the outer half of that box may be closed. Go2: 0.14 + 0.4 - 0.05 = 0.49 m, ANYmal: 0.30 + 0.4 - 0.10 = 0.60 m."""
    return abs(foot_y) + close_m - 0.5 * abs(reach_y)


def ground_change(way, given, measured, now, near_m, change_m):
    """What the height map has learnt about the ground within near_m of way (N x 2, map frame) since ART planned it: ('ground_changed',
    (x, y)) where it is more than change_m off, ('ground_lost', (x, y)) where it was measured and is not any longer, or None.
    given: the map ART got then (Grid: measured cells, filled holes, the ground assumed under the robot), measured: the measured cells of
    it alone, now: the measured cells of now. What is only assumed now says nothing. What was assumed then does: ART planned over it, so a
    step or an object that is found there is a change."""
    way = resample(polyline(way), 0.1, float('inf'))
    if len(way) < 2:
        return None
    x, y = np.broadcast_arrays(*now.centres())
    box = (x >= way[:, 0].min() - near_m) & (x <= way[:, 0].max() + near_m) & \
          (y >= way[:, 1].min() - near_m) & (y <= way[:, 1].max() + near_m)
    x, y, z = x[box], y[box], now.z[box]
    near = (np.hypot(x[:, None] - way[None, :, 0], y[:, None] - way[None, :, 1]) <= near_m).any(axis=1)
    x, y, z = x[near], y[near], z[near]
    i, j = np.floor((x - given.x0) / given.res).astype(int), np.floor((y - given.y0) / given.res).astype(int)
    inside = (i >= 0) & (i < given.nx) & (j >= 0) & (j < given.ny)      # the window has moved with the robot since
    x, y, z, i, j = x[inside], y[inside], z[inside], i[inside], j[inside]
    off = np.abs(z - given.z[i, j])
    off = np.where(np.isfinite(off), off, 0.0)
    if len(off) and off.max() > change_m:
        k = int(off.argmax())
        return 'ground_changed', (float(x[k]), float(y[k]))
    lost = np.nonzero(np.isfinite(measured.z[i, j]) & ~np.isfinite(z))[0]
    return ('ground_lost', (float(x[lost[0]]), float(y[lost[0]]))) if len(lost) else None


def straight_free(start, end, ground, passable, flat_m):
    """False if the map shows something on the straight line from start to end (x, y): a cell that is closed for ART (passable, the layer
    of slope_traversability, 0 = closed) or a wall or an edge (measured cells more than flat_m apart in height among a cell of the line and
    its eight neighbours, as in LiveObstacles). Ground nobody has measured and the part outside the map window count as free: the goals
    of an exploration planner lie at the edge of the known ground, and the adapter approaches them too."""
    steps = max(1, int(math.ceil(_dist(start, end) / (0.5 * ground.res))))
    cells = {ground.index(start[0] + (end[0] - start[0]) * k / steps, start[1] + (end[1] - start[1]) * k / steps)
             for k in range(steps + 1)}
    for i, j in cells - {None}:
        near = ground.z[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2]
        near = near[np.isfinite(near)]
        if passable[i, j] <= 0.0 or (len(near) and float(near.max() - near.min()) > flat_m):
            return False
    return True


class Follower:
    """The AEDE path follower (pathFollower.cpp) as far as it says how long a way takes: it heads for the first point of the way
    that is lookAheadDis or more from it, turns in place while that lies more than dirDiffThre off its heading and walks otherwise.
    The values are its own parameters under their own names; the defaults are those of the program, for a parameter that is not set."""
    PARAMETERS = ('lookAheadDis', 'dirDiffThre', 'maxYawRate', 'yawRateGain', 'stopYawRateGain', 'maxAccel', 'maxSpeed',
                  'autonomySpeed')

    def __init__(self, lookAheadDis=0.5, dirDiffThre=0.1, maxYawRate=45.0, yawRateGain=7.5, stopYawRateGain=7.5, maxAccel=1.0,
                 maxSpeed=1.0, autonomySpeed=1.0):
        self.look_ahead, self.turn_in_place, self.yaw_rate = lookAheadDis, dirDiffThre, math.radians(maxYawRate)
        self.gain, self.stop_gain, self.accel = yawRateGain, stopYawRateGain, maxAccel
        self.speed = max(0.05, min(autonomySpeed, maxSpeed))

    def arrival_s(self, way, pose, speed=0.0, step_s=0.05, limit_s=150.0):
        """Seconds until the robot, now at pose (x, y, yaw) and walking at speed, is at the end of way (N x 2, map frame, from the
        robot's place on). Stepped as the follower steps it, because adding up lengths and corners is too rough: it put 82 % of the pairs
        of recorded ways in the right order, stepping all of them (pairs more than 2 s apart, against a model of the follower)."""
        points = resample(polyline(way), 0.1, float('inf')).tolist()
        if len(points) < 2:
            return 0.0
        (x, y, yaw), t, k, last = pose, 0.0, 0, len(points) - 1
        while t < limit_s:
            while k < last and _dist(points[k], (x, y)) < self.look_ahead:
                k += 1
            if k == last and _dist(points[k], (x, y)) < self.look_ahead:
                break
            off = math.atan2(points[k][1] - y, points[k][0] - x) - yaw
            off = math.atan2(math.sin(off), math.cos(off))
            gain = self.stop_gain if speed < 0.02 * self.accel else self.gain
            yaw += max(-self.yaw_rate, min(self.yaw_rate, gain * off)) * step_s
            walk = abs(off) < self.turn_in_place
            speed = min(self.speed, speed + self.accel * step_s) if walk else max(0.0, speed - self.accel * step_s)
            x, y, t = x + speed * math.cos(yaw) * step_s, y + speed * math.sin(yaw) * step_s, t + step_s
        return t + _dist(points[last], (x, y)) / self.speed


class KeepWay:
    """SKID_ART_KEEP_WAY: a robot that follows a way does not leave it without a reason.

    ART answers once a second, each time with another way (a sampling planner), and without this rule the adapter takes almost every one:
    in 61 calculated crossings with a Husky (live obstacles on) the way was changed 535 times, 411 times although the old one stayed
    free for the next 10 s. A way that begins behind the robot costs a turn in place of up to 9 s; most of the time of the nine stands
    over 5 s was turning for ways that were replaced before the robot walked on them.

    choose() compares the way the robot follows with the newest answer. The way is good while
      - the robot is on it, within half_width of it: that strip is what ART kept free of the marks of the scans (an edge or a bar of its
        height map may lie nearer, 0.2 to 0.4 m beside the way). Nobody has planned over the ground between the
        way and a robot that is farther off, because it slipped, was pushed or its pose jumped, and the follower walks straight back:
        without this it went over a step or a bar 0.35 m high, which the map had all the time, in 24 of 24 calculated slips of 0.9 to 1.4 m;
      - nothing the scans show (LiveObstacles.places) lies within half_length x half_width of the rest of it. half_width is what ART
        keeps for a new way (planner_margin): with the body's box alone, which is narrower, the robot went round a standing Husky too
        late and touched it in 1 of 10 calculated crossings;
      - the ground within ground_near_m of the rest is, where it is measured, within ground_change_m of what ART was given, and none
        of it was lost (ground_change). The marks of the scans leave out what the height map has (LiveObstacles), so without this a robot that
        keeps its way walks into what the map learns late: across a bar 0.6 m high in 4 of 4 calculated trials;
      - it was planned for this goal or for one within goal_jump_m of it (as in Navigator.plan_valid), at most keep_s ago, and
        left_m of it are left: the follower slows down over the last 0.85 m, and in the second until the next answer it walks 0.5 m.
    Otherwise the new way is taken at once. A good way is left only if the robot arrives sooner on the new one, turning included (arrivals).

    A new way that is blocked farther ahead (its next metre is checked before, in the adapter) is not taken: it would be left again
    with the next answer. It is taken all the same where the way of now leads to another goal or over ground that has changed, or where the
    robot is off it, for which no other check would stop the robot, and where the robot stands at the end of its way."""

    def __init__(self, follower, half_width, half_length=0.6, ground_near_m=0.35, ground_change_m=0.10, keep_s=10.0, left_m=1.35,
                 goal_jump_m=1.0, reach_m=0.35, same_end_m=0.5, flat_m=0.3, compare_m=2.0):
        self.follower, self.half_width, self.half_length = follower, half_width, half_length
        self.ground_near, self.ground_change = ground_near_m, ground_change_m       # the latter: ART's reach of a foot, z
        self.keep, self.left, self.goal_jump, self.reach = keep_s, left_m, goal_jump_m, reach_m
        self.same_end = same_end_m      # ART takes any place this near to the target it is asked for (goal_radius)
        self.flat, self.compare = flat_m, compare_m

    def fault(self, t, pose, goal, way, rest, off, places, ground):
        """(why the robot may not stay on way (Plan; rest: of its points, from the robot on, which is off m beside it), the place (x, y) or
        None), or (None, None)."""
        if _dist(way.goal, goal) > self.goal_jump:
            return 'other_goal', None
        if off > self.half_width:
            return 'off_way', None
        change = ground_change(rest, way.given, way.measured, ground, self.ground_near, self.ground_change)
        if change is not None:
            return change
        at = way_blocked(way.points, pose, places, float('inf'), self.half_length, self.half_width)
        if at is not None:
            return 'blocked', at
        if t - way.stamp > self.keep:
            return 'old', None
        return ('ends' if path_length(rest) < self.left else None), None

    def arrivals(self, pose, speed, goal, rest, new, ground, passable):
        """Seconds until the robot is at the goal along rest and along new (N x 2 each, from the robot on). Most ways end short of the
        goal: ART is asked for a point at most target_max_m ahead. Nobody has planned the straight piece from there to the goal, so it
        counts only where the map shows nothing on it (straight_free); else that way does not lead to the goal: None. Two ways that end at
        the same place have the same piece before them and can be compared whatever lies there: a goal beside a wall, a robot that turns."""
        same = _dist(rest[-1], new[-1]) <= self.same_end
        return [self.follower.arrival_s(np.vstack([way, goal[:2]]), pose, speed)
                if same or _dist(way[-1], goal) <= self.reach or straight_free(way[-1], goal, ground, passable, self.flat) else None
                for way in (rest, new)]

    def choose(self, t, pose, speed, goal, way, new, live, ground, passable):
        """What the robot at pose (x, y, yaw), walking at speed, does when ART answers with the way new (Plan) while it follows way
        (Plan). live: LiveObstacles; ground: the measured cells of now (Grid); passable: the layer that closes cells for ART. Returns a
        dict for the log: decision 'keep' or 'new'; why: 'good' (not left: the new way is not sooner), 'new_blocked' (the new way is not
        taken: instead_of says what for), 'new_empty' (it has no length from here), 'blocked', 'ground_changed', 'ground_lost',
        'other_goal', 'off_way', 'old', 'ends', 'sooner'; at: the place of it; age_s and rest_m of the way; off_way_m: how far the robot is
        from it; arrive_s [on the way, on the new one]; deviation_m: how far the first compare_m of the new way lie from it, which tells a
        new route from a slightly better line."""
        rest, off = trim_to_robot(polyline(way.points), pose)
        after = trim_to_robot(polyline(new.points), pose)[0]
        left = path_length(rest)
        out = dict(decision='new', why='ends', age_s=round(t - way.stamp, 1), rest_m=round(left, 2))
        if path_length(after) < 1e-3:
            return dict(out, decision='keep', why='new_empty')
        if left <= self.reach:
            return out
        out['deviation_m'] = round(path_deviation(resample(after, 0.1, self.compare), rest, self.compare), 2)
        out['off_way_m'] = round(off, 2)
        why, at = self.fault(t, pose, goal, way, rest, off, live.places(), ground)
        if why is None:
            arrive = self.arrivals(pose, speed, goal, rest, after, ground, passable)
            out['arrive_s'] = [None if s is None else round(s, 1) for s in arrive]
            if arrive[1] is not None and (arrive[0] is None or arrive[1] < arrive[0]):
                why = 'sooner'
        if why is None:
            return dict(out, decision='keep', why='good')
        if why not in ('other_goal', 'off_way', 'ground_changed', 'ground_lost'):
            blocked = way_blocked(new.points, pose, live.places(), float('inf'), live.half_length, live.half_width)
            if blocked is not None:
                return dict(out, decision='keep', why='new_blocked', instead_of=why, at=[round(v, 2) for v in blocked])
        out['why'] = why
        return out if at is None else dict(out, at=[round(v, 2) for v in at])


# ------------------------------------------------------------------------------------------------ navigator
class ResetPacer:
    """When to ask the exploration planner for a new waypoint (SKID_ART_TARE_RESET): on entering UNREACHABLE and then
    every period_s while the state stays UNREACHABLE; any other state rearms it."""

    def __init__(self, period_s=10.0):
        self.period = float(period_s)
        self.last = None

    def due(self, state, t):
        if state != 'UNREACHABLE':
            self.last = None
            return False
        if self.last is None or t - self.last >= self.period or t < self.last:
            self.last = t
            return True
        return False


class BlockedGoals:
    """Regions around exploration-planner waypoints that ART gave up on (SKID_ART_TARE_BLOCK): a disc of radius_m
    around each, kept for the rest of the run. TARE takes them as its no-go boundary, so its viewpoints there stop
    being candidates and it plans its tour without them. A goal is not blocked while the robot is within
    radius_m + robot_clear_m of it (that would put the robot's own place out of bounds) or when it lies inside a
    disc that is already blocked."""

    def __init__(self, radius_m=1.5, robot_clear_m=0.5, sides=12):
        self.radius = float(radius_m)
        self.robot_clear = float(robot_clear_m)
        self.sides = int(sides)
        self.centres = []

    def add(self, goal, robot):
        if goal is None or self.radius <= 0.0 or not all(math.isfinite(v) for v in goal[:2]):
            return False
        if robot is not None and _dist(robot, goal) <= self.radius + self.robot_clear:
            return False
        if any(_dist(c, goal) <= self.radius for c in self.centres):
            return False
        self.centres.append((float(goal[0]), float(goal[1])))
        return True

    def polygon(self):
        """All discs as one TARE no-go message: [(x, y, id)], the polygons told apart by z = their index (TARE's
        NogoBoundaryCallback). The polygon circumscribes the disc."""
        r = self.radius / math.cos(math.pi / self.sides)
        return [(cx + r * math.cos(2.0 * math.pi * k / self.sides), cy + r * math.sin(2.0 * math.pi * k / self.sides),
                 float(i)) for i, (cx, cy) in enumerate(self.centres) for k in range(self.sides)]


class Config:
    reach_m = 0.35            # the goal counts as reached within this distance
    goal_change_m = 0.3       # a goal that moved more than this is a new goal (the path follower uses 0.30 m too)
    goal_jump_m = 1.0         # a new goal farther than this from the last one makes the current path invalid at once
    goal_timeout_s = 2.0      # no goal message for this long: IDLE
    plan_period_s = 1.0       # from the start of one planning call to the start of the next
    call_timeout_s = 4.0      # a planning call that takes longer counts as failed
    path_keep_s = 5.0         # a path older than this is no longer followed (age = time since its planning started)
    unreachable_s = 8.0       # no valid path for the goal for this long: UNREACHABLE
    no_solution_s = 12.0      # the same while ART's answer is that it ran out of planning time (it goes on from
                              # what it has checked so far, also while UNREACHABLE: a long way round an obstacle
                              # takes several calls)
    retry_period_s = 3.0      # planning period while UNREACHABLE
    backoff_step_m = 0.5      # a goal ART refuses (in an obstacle, on ground it does not know) is approached:
                              # targets this much shorter on the line from the robot, step by step
    min_target_m = 0.8        # a target short of the goal must be at least this far from the robot
    window_margin_m = 1.0     # goals are clipped to the map window shrunk by this
    known_radius_m = 0.5      # a target needs known ground within this radius (ART's goal_radius)
    probe_every = 3           # after this many successes with a shortened target, try one step nearer to the goal
    min_fails = 2             # failed attempts needed before UNREACHABLE
    goal_switch_keep_s = 0.0  # after a goal jump the old path is still followed for this long, or until there is
                              # a path for the new goal (0: dropped at once) ...
    goal_switch_angle_rad = 1.0   # ... if the new goal lies within this angle of where the old path leads
    target_max_m = 0.0        # ART is asked for a target at most this far from the robot on the line to the goal
                              # (0: the goal itself); the target moves on with the robot
    goal_retry_calls = 0      # no path to any target on the way and ART ran out of planning time for the far
                              # target (the goal itself, or the point target_max_m ahead): that target is asked
                              # for this many times in a row before the nearer targets are tried again (ART goes
                              # on from what it has checked only while the target stays the same; 0: never)
    no_solution_tries = 0     # after this many answers "ran out of planning time" in a row for one target the
    no_solution_step_m = 1.0  # next target is this much nearer to the robot (0: the same target for ever)
    stuck_s = 0.0             # the follower has had a path to walk on for this long in all and the robot is still
    stuck_move_m = 1.0        # within this distance of where that time began (a bank it does not climb, a slope
    stuck_bearing_rad = 0.25  # it creeps up, something its map does not show): the place ahead is closed for ART
                              # (0: never). Walking is expected while the path lies within stuck_bearing_rad of
                              # the heading (the path follower's dirDiffThre); turning in place does not count
    block_ahead_m = 1.6       # the closed place: discs this far ahead of the robot,
    block_radius_m = 0.7      # of this radius: one straight ahead and one to either side,
    block_side_m = 1.2        # this far to the left and to the right (0: only the one ahead),
    block_s = 120.0           # for this long
    footprint_roll_deg = 0.0  # a path is refused if the ground under the four feet, at a pose and heading of the
                              # path, is a cross slope steeper than this (0: no check): see path_cross_slope
    footprint_climb_deg = 0.0 # ... or rises ahead more steeply than this (0: no check)
    footprint_check_m = 3.0   # the path is checked this far ahead of the robot,
    footprint_skip_m = 0.6    # from this far on (the robot must be able to leave the place it stands on)
    footprint_half_length_m = 0.45   # the feet: this far to the front and the back,
    footprint_half_width_m = 0.30    # and to either side of the body centre
    footprint_patch_m = 0.3   # the ground under a foot: the known cells within this radius, their mean height
                              # (0.3: about seven cells of a 0.2 m map per foot; the discs of the left and the
                              # right feet touch)
    footprint_block_m = 0.5   # a refused pose is closed for ART as a disc of this radius for block_s
    goal_side_timer = False   # SKID_ART_GOAL_FIX (set by the adapter from ~art_goal_fix; off = the behaviour before):
                              # a path to a target nearer than the goal because targets on the way were refused
                              # (a back-off) keeps the robot walking but does not restart the goal's no-path time
                              # nor its fail count; only a path to the far target (refused 0: the goal, or the
                              # target_max_m point on the line to it) or progress (the distance to the goal fell
                              # by stuck_move_m since the last restart) does. Run 4eTueu, robot2 goal 16: back-off
                              # paths restarted it until 168.7 s, UNREACHABLE at 185.7 s, 29 s after the goal.
    forward_stuck = False     # SKID_ANYMAL_NAV_FIX (set by the adapter from ~anymal_nav_fix; off = the behaviour
                              # before): stuck also needs the body's forward way in the counted time, the sum of each
                              # pose step along the heading (= integral of base vx dt, signed: slipping back counts
                              # against it), below stuck_move_m; stuck_move_m of it starts a new count, as leaving
                              # the circle does. Runs 9H8WLh 82.7 / 135.7 s and 0V4GS3 86.4 s: 3.1-3.5 m walked inside
                              # the 1 m circle (turned in place between short goals) were taken as stuck.
    look_start_rad = 0.35     # no path and the goal is this far off the robot's heading: turn to the goal
    look_stop_rad = 0.2       # ... until it is within this (above the path follower's dirDiffThre 0.1: the turn
                              # ends before the follower would start to walk)

    def __init__(self, **values):
        for key, value in values.items():
            if not hasattr(Config, key):
                raise KeyError(key)
            setattr(self, key, type(getattr(Config, key))(value))


REFUSED = ('invalid_goal', 'unknown', 'empty_path')   # answers that say: not this target
# SKID_ART_GOAL_FIX: ART's ~valid_goal (art_planner.patch, Planner::nearestValidGoal: its own body box and feet test,
# without planning) found no valid pose within valid_goal_radius_m of the target
NO_VALID_GOAL = 'no_valid_goal'


def valid_goal_target(target, robot, answer):
    """The target to plan to after ART's ~valid_goal answered (SKID_ART_GOAL_FIX): answer is the valid pose
    (x, y) or None. Returns (x, y) or None (no valid goal). The valid pose may lie beside the target; it is used
    as it is (ART tests the goal there and plans to it)."""
    if answer is None:
        return None
    return (float(answer[0]), float(answer[1]))


class Plan:
    def __init__(self, points, stamp, goal_id, goal, target, back, clipped):
        self.points, self.stamp, self.goal_id = points, stamp, goal_id
        self.goal, self.target, self.back, self.clipped = goal, target, back, clipped
        self.length = path_length(points)
        # the newest call that ART answered with a path, its start and its goal: of this way, or of an answer after it (Navigator.keep)
        self.confirmed, self.confirmed_goal = stamp, goal
        self.given = self.measured = None   # SKID_ART_KEEP_WAY: the map ART was given (Grid), and the measured cells of it alone


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class Navigator:
    """Decides what to ask ART for and what the robot's navigation state is. Time is passed in (seconds)."""

    def __init__(self, config=None):
        self.cfg = config or Config()
        self.goal = None            # (x, y, z)
        self.goal_id = 0
        self.goal_since = None
        self.goal_seen = None
        self.stop = 0
        self.plan = None            # the newest successful plan; with SKID_ART_KEEP_WAY the one the robot follows (keep)
        self.inflight = None        # request being planned
        self.next_plan = 0.0
        self.back = 0.0             # metres short of the goal currently asked for
        self.successes_at_back = 0
        self.no_path_since = None
        self.fails = 0              # consecutive failed attempts for this goal
        self.rounds = 0             # times every target between the goal and the robot was tried in vain
        self.reason = 'no_goal'
        self.had_path = False       # a path was found for this goal before
        self.last_call_s = None
        self.calls = 0
        self.timeouts = 0
        self.rejected_goals = 0     # goals that became UNREACHABLE
        self._unreachable_counted = False
        self.carry_until = None     # the path of the goal before a jump may be followed until then
        self.no_solution_run = 0    # answers "no solution" in a row for the present target
        self.goal_no_solution = False   # ART ran out of planning time for the far target in this round
        self.patient = 0            # calls left in which the far target is asked for (goal_retry_calls)
        self.looking = False        # turning to the goal (look_bearing)
        self.blocks = []            # (x, y, radius, until, number, 'stuck' | 'tilt'): places closed for ART
        self.block_events = 0       # number of the newest such place
        self.stuck_events = 0
        self.slope_events = 0       # paths refused for a cross slope
        self.path_roll_deg = None   # the steepest cross slope under the feet along the last path ART gave (degrees)
        self.path_climb_deg = None  # the steepest rise ahead under the feet along it (degrees)
        self.path_ground = {}       # where those are: roll_at, climb_at, unknown, each (x, y, heading) or None
        self._stuck_at, self._stuck_time, self._stuck_seen = None, 0.0, None
        self._stuck_forward, self._stuck_last = 0.0, None   # forward_stuck: way along the heading, last pose
        # goal_side_timer: when the goal's no-path time last restarted (a goal-side path, progress or a new goal),
        # the distance to the goal then (None: not measured yet), and the reason of the newest failure
        self.goal_side_t, self.goal_side_dist, self.last_fail = None, None, None
        # SKID_ART_MAP_STALE (set by the adapter from MapStaleWatch; always False when the switch is off): no known
        # ground is then reported as map_stale, the map's fault and not the goal's
        self.map_stale = False
        self._unseen = None         # not_seen: where the first such path was given up, for which goal, when, how many since

    # ------------------------------------------------------------------ inputs
    def set_goal(self, t, goal, robot=None):
        """A goal as it comes in. robot: its place, with SKID_ART_KEEP_WAY only (_leads_towards). True if it is a new one."""
        goal = (float(goal[0]), float(goal[1]), float(goal[2]) if len(goal) > 2 else 0.0)
        if not all(math.isfinite(v) for v in goal):
            return False
        new = self.goal is None or self.goal_seen is None or t - self.goal_seen > self.cfg.goal_timeout_s or \
            _dist(goal, self.goal) > self.cfg.goal_change_m
        if new:
            near = self.goal is not None and _dist(goal, self.goal) <= self.cfg.goal_jump_m and \
                self.goal_seen is not None and t - self.goal_seen <= self.cfg.goal_timeout_s
            self.goal_id += 1
            self.goal_since = t
            if not near:
                # A goal that only crept on (the look-ahead point of an exploration planner) lies on the same
                # ground: what ART refused there it refuses again, so the distance short of the goal is kept.
                self.back, self.successes_at_back, self.no_solution_run = 0.0, 0, 0
            self.had_path = False
            self.next_plan = min(self.next_plan, t)
            if not near:
                # A different place: the failures of the old goal say nothing about it. With goal_switch_keep_s
                # the robot walks on along the old path while that leads towards the new goal, until ART has a
                # path for the new goal (measured without: the robot stood 19 % of a run waiting for it).
                if self.cfg.goal_switch_keep_s > 0.0 and self.plan_valid(t) and \
                        self._leads_towards(self.plan, goal, robot):
                    self.carry_until = t + self.cfg.goal_switch_keep_s
                else:
                    self.plan, self.carry_until = None, None
                self.no_path_since, self.fails, self.rounds = t, 0, 0
                self._unreachable_counted = False
                self.goal_no_solution, self.patient = False, 0
                self.goal_side_t, self.goal_side_dist, self.last_fail = t, None, None
            elif self.no_path_since is None and not self.plan_valid(t):
                self.no_path_since = t
            self.goal = goal
        self.goal_seen = t
        return new

    def _leads_towards(self, plan, goal, robot=None):
        """True if goal lies within goal_switch_angle_rad of where plan leads (its direction over the first 2 m,
        seen from its start or, with robot, from the robot's place on it: a way that is kept began behind the robot)."""
        points = plan.points if robot is None else trim_to_robot(plan.points, robot)[0]
        if len(points) < 2:
            return False
        x0, y0 = float(points[0][0]), float(points[0][1])
        ahead, run = points[-1], 0.0
        for a, b in zip(points[:-1], points[1:]):
            run += math.hypot(b[0] - a[0], b[1] - a[1])
            if run >= 2.0:
                ahead = b
                break
        along = math.atan2(ahead[1] - y0, ahead[0] - x0)
        to_goal = math.atan2(goal[1] - y0, goal[0] - x0)
        return abs(math.atan2(math.sin(to_goal - along), math.cos(to_goal - along))) <= self.cfg.goal_switch_angle_rad

    def set_stop(self, level):
        self.stop = int(level)

    # ---------------------------------------------------------------- planning
    def goal_fresh(self, t):
        return self.goal is not None and self.goal_seen is not None and t - self.goal_seen <= self.cfg.goal_timeout_s

    def reached(self, robot):
        return self.goal is not None and _dist(robot, self.goal) <= self.cfg.reach_m

    def plan_valid(self, t):
        """A path that may be followed now: young enough and planned for this goal or one close to it."""
        p = self.plan
        return p is not None and self.goal is not None and 0.0 <= t - p.confirmed <= self.cfg.path_keep_s and \
            (p.goal_id == self.goal_id or _dist(p.confirmed_goal, self.goal) <= self.cfg.goal_jump_m or
             (self.carry_until is not None and t <= self.carry_until))

    def keep(self, way):
        """SKID_ART_KEEP_WAY: ART has just answered (self.plan), but the robot goes on along way, the Plan it follows. The answer counts
        all the same: ART has a path for the goal, so nothing failed, and way may be followed for another path_keep_s (a robot that ART
        does not answer stops, as without the option). So does the goal of the answer: a goal that creeps on step by step, more than
        goal_jump_m in all since way was planned, ends way at the next answer (KeepWay.fault) and does not stop the robot before it. The rules
        for a stuck robot and for a new goal and the status look at way from now on: it is where the robot goes."""
        way.confirmed, way.confirmed_goal, way.goal_id = self.plan.confirmed, self.plan.confirmed_goal, self.plan.goal_id
        self.plan = way

    def plan_current(self, t):
        return self.plan_valid(t) and self.plan.goal_id == self.goal_id

    def may_follow(self, t, robot):
        """True while the follower may have a path: a goal that is still being sent and not reached, and a valid
        path for it. Otherwise the adapter publishes the one-pose path (the robot stands)."""
        return robot is not None and self.goal_fresh(t) and self.plan_valid(t) and not self.reached(robot)

    def watch(self, t, pose, walking=True):
        """Call regularly with the pose (x, y, yaw). True when the robot has just been found stuck: it had a path
        to walk on for stuck_s in all (time in which it turns in place or is held does not count) and is still
        within stuck_move_m of where that time began. walking: False while the command to the drive asks for no
        translation, whoever decided that (the follower stops the ANYmal for 5 s when it tilts 20 degrees, the
        mission slows and stops robots): that time does not count either. The place ahead is then closed for block_s (see open_blocks)
        and the path is dropped, so that the next one avoids it. Measured on Campus: before a bank of 0.2 to 0.3 m
        the ANYmal C walks, slips back, turns and walks again, 0.3 to 0.5 m to and fro for more than a minute."""
        cfg = self.cfg
        self.blocks = [b for b in self.blocks if b[3] > t]
        if cfg.goal_side_timer and pose is not None and self.goal is not None:
            d = _dist(pose, self.goal)
            if self.goal_side_dist is None:
                self.goal_side_dist = d
            elif d <= self.goal_side_dist - cfg.stuck_move_m:      # progress: restarts the goal's no-path time
                self.goal_side_t, self.goal_side_dist = t, d
                self.fails, self.rounds = 0, 0
        if cfg.stuck_s <= 0.0 or pose is None:
            return False
        dt = 0.0 if self._stuck_seen is None else min(0.5, max(0.0, t - self._stuck_seen))
        self._stuck_seen = t
        last, self._stuck_last = self._stuck_last, pose
        if cfg.forward_stuck and last is not None:
            dx, dy = pose[0] - last[0], pose[1] - last[1]
            self._stuck_forward += dx * math.cos(last[2]) + dy * math.sin(last[2])
        if self._stuck_at is None or _dist(pose, self._stuck_at) > cfg.stuck_move_m or \
                (cfg.forward_stuck and self._stuck_forward >= cfg.stuck_move_m):
            self._stuck_at, self._stuck_time, self._stuck_forward = (pose[0], pose[1]), 0.0, 0.0
            return False
        if walking and self.stop == 0 and self.may_follow(t, pose):
            points, left, _ = follower_path(self.plan.points, pose, 4.0, 0.1)
            bearing = path_bearing(points)
            if left > 0.5 and bearing is not None and abs(bearing) < cfg.stuck_bearing_rad:
                self._stuck_time += dt
        if self._stuck_time < cfg.stuck_s:
            return False
        c, s = math.cos(pose[2]), math.sin(pose[2])
        self.stuck_events += 1
        self.block_events += 1
        for side in ((0.0,) if cfg.block_side_m <= 0.0 else (0.0, cfg.block_side_m, -cfg.block_side_m)):
            self.blocks.append((pose[0] + cfg.block_ahead_m * c - side * s, pose[1] + cfg.block_ahead_m * s + side * c,
                                cfg.block_radius_m, t + cfg.block_s, self.block_events, 'stuck'))
        self._stuck_at, self._stuck_time, self._stuck_forward = None, 0.0, 0.0
        self.plan, self.carry_until = None, None
        self.reason = 'stuck'
        if self.no_path_since is None:
            self.no_path_since = t
        self.next_plan = min(self.next_plan, t + 0.5)      # after the next map, which has the place closed
        return True

    def close_live(self, t, at, radius, hold_s):
        """SKID_ART_LIVE_OBSTACLES: something stands in the way at (x, y): closed for ART for hold_s."""
        self.blocks = [b for b in self.blocks if not (b[5] == 'live' and _dist(at, b) < 0.5 * radius)]
        self.block_events += 1
        self.blocks.append((at[0], at[1], radius, t + hold_s, self.block_events, 'live'))

    def drop_path(self, t, reason):
        """The path may not be followed any longer (SKID_ART_LIVE_OBSTACLES: something stands in it): the robot stands
        and ART is asked again after the next map, which has the place closed."""
        self.plan, self.carry_until = None, None
        self.reason = reason
        if self.no_path_since is None:
            self.no_path_since = t
        self.next_plan = min(self.next_plan, t + 0.3)

    def not_seen(self, t, robot):
        """SKID_ART_LOOK_FIRST: the path could not be looked at and is dropped. ART may find such a path again and again, and each
        one would start the goal's no-path time anew: from the third on within 1 m the time runs from the first one, so that
        the goal becomes UNREACHABLE and the exploration planner hears of it."""
        first = self._unseen
        if first is None or _dist(first[0], robot) > 1.0 or _dist(first[1], self.goal) > self.cfg.goal_jump_m:
            first = [(robot[0], robot[1]), self.goal, t, 0]
        first[3] += 1
        self._unseen = first
        self.drop_path(t, 'not_seen')
        self.last_fail = 'not_seen'
        if first[3] >= 3:
            self.no_path_since, self.fails = first[2], max(self.fails, first[3] - 1)
            self.goal_side_t = first[2] if self.goal_side_t is None else min(self.goal_side_t, first[2])

    def no_room(self, t, robot):
        """SKID_ART_TURN_ROOM: the robot has no room to turn to where it should go. As a path that cannot be looked at (not_seen):
        when it happens again and again in one place the goal becomes UNREACHABLE after unreachable_s, and whoever sent
        the goal hears of it as of any other goal without a path."""
        self.not_seen(t, robot)
        self.reason = self.last_fail = 'no_turn_room'

    def open_blocks(self, t):
        return [b[:3] for b in self.blocks if b[3] > t]

    def request(self, t, robot, grid, seen=None):
        """The next planning request, or None. grid: the conditioned height map (Grid); seen: the same map without
        the ground assumed under the robot. A target needs ground in seen near it: with the assumed ground the
        robot would walk on into ground nobody has seen, 1.5 m at a time."""
        if self.inflight is not None or t < self.next_plan:
            return None
        if not self.goal_fresh(t) or self.reached(robot) or grid is None:
            return None
        cfg = self.cfg
        goal, clipped = clip_to_window(robot, self.goal, grid, cfg.window_margin_m)
        back, cap = self.back, 0.0
        if cfg.target_max_m > 0.0:
            # Not farther than target_max_m: ART finds a path to a point a few metres ahead in most calls and to
            # one 6 to 8 m ahead in one of eight (measured); the follower uses the first 4 m of a path anyway.
            cap = max(0.0, _dist(robot, goal) - cfg.target_max_m)
        if self.patient > 0:
            # the far target (the goal itself, or the point target_max_m ahead), whatever was refused before
            far = target_back(robot, goal, cap)
            if far is not None and (cap > 0.0 or not clipped) and \
                    (seen if seen is not None else grid).known_near(far[0], far[1], cfg.known_radius_m):
                back = cap
            else:
                self.patient = 0
        if self.patient <= 0:
            back = max(back, cap)
        target = None
        while True:
            candidate = target_back(robot, goal, back)
            if candidate is None or (back > 0.0 and _dist(robot, candidate) < cfg.min_target_m):
                break
            if (seen if seen is not None else grid).known_near(candidate[0], candidate[1], cfg.known_radius_m):
                target = candidate
                break
            back += cfg.backoff_step_m
        self.next_plan = t + (cfg.retry_period_s if self.unreachable(t) else cfg.plan_period_s)
        if target is None:
            # No known ground anywhere between the robot and the goal, or ART found no path to any target on the
            # way: nothing to ask ART for now; the next round starts at the far end again.
            self._failed(t, 'no_solution' if self.reason == 'no_solution' and self.back > 0.0 else
                         'map_stale' if self.map_stale else 'no_known_ground', exhausted=True)
            return None
        # refused: how far short of the goal the target is because nearer targets failed (what is remembered);
        # the part that only target_max_m asks for moves on with the robot and is not.
        self.inflight = dict(t=t, goal_id=self.goal_id, goal=self.goal, target=target, back=back, clipped=clipped,
                             robot=(robot[0], robot[1]), timed_out=False,
                             refused=back if back > cap + 1e-6 else 0.0)
        self.calls += 1
        return self.inflight

    def result(self, t, request, ok, points=None, reason='no_solution', duration=None):
        """The answer to a request. points: the path in the map frame. Returns True if it became the plan."""
        if self.inflight is request:
            self.inflight = None
        self.last_call_s = duration
        if request['goal_id'] != self.goal_id and (self.goal is None or
                                                    _dist(request['goal'], self.goal) > self.cfg.goal_jump_m):
            self.next_plan = min(self.next_plan, t)     # the goal moved away while planning: plan again at once
            return False
        if request['timed_out'] or t - request['t'] > self.cfg.path_keep_s:
            if not request['timed_out']:
                self._failed(t, 'late', back=request['back'])
            return False
        path = polyline(points) if ok and points is not None else np.zeros((0, 2))
        if not ok and reason == NO_VALID_GOAL:
            # SKID_ART_GOAL_FIX: ART's own goal test found no valid pose within valid_goal_radius_m of the target
            # (nor of the goal): no nearer target on the line helps either; UNREACHABLE after min_fails rounds.
            self._failed(t, NO_VALID_GOAL, exhausted=True)
            return False
        if not ok or len(path) < 2:
            self._failed(t, reason if not ok else 'empty_path', back=request['back'],
                         far=request.get('refused', request['back']) <= 0.0)
            return False
        cfg, grid = self.cfg, request.get('grid')
        if grid is not None and request.get('robot') is not None:
            # the cross slope along the path, from the map the path was planned on; recorded with or without a limit
            ask = path_cross_slope(grid, path, request['robot'], cfg)
            self.path_roll_deg = round(math.degrees(ask['roll']), 1) if ask['roll'] is not None else None
            self.path_climb_deg = round(math.degrees(ask['climb']), 1) if ask['climb'] is not None else None
            self.path_ground = {k: [round(v, 3) for v in ask[k]] if ask[k] is not None else None
                                for k in ('roll_at', 'climb_at', 'unknown')}
            roll_limit, climb_limit = math.radians(cfg.footprint_roll_deg), math.radians(cfg.footprint_climb_deg)
            bad = None
            if roll_limit > 0.0 and ask['roll'] is not None and abs(ask['roll']) > roll_limit:
                bad = ask['roll_at']
            elif climb_limit > 0.0 and ask['climb'] is not None and ask['climb'] > climb_limit:
                bad = ask['climb_at']
            elif roll_limit > 0.0 or climb_limit > 0.0:
                bad = ask['unknown']
            if bad is not None:
                # Refused: the pose is closed for ART as a disc (unless one is there already), and ART is asked
                # again; a foot over ground nobody has seen counts the same (the LiDAR looks forward only: what
                # lies beside the route is the side it has not seen).
                if not any(b[5] == 'slope' and b[3] > t and _dist(bad, b) < 0.5 * cfg.footprint_block_m for b in self.blocks):
                    self.slope_events += 1
                    self.block_events += 1
                    self.blocks.append((bad[0], bad[1], cfg.footprint_block_m, t + cfg.block_s, self.block_events, 'slope'))
                self._failed(t, 'cross_slope', back=request['back'])
                self.next_plan = min(self.next_plan, t + 0.5)      # after the next map, which has the place closed
                return False
        self.carry_until = None           # a path for the present goal: the path of the goal before is over
        self.no_solution_run = 0
        self.goal_no_solution, self.patient = False, 0
        self.plan = Plan(path, request['t'], request['goal_id'], request['goal'], request['target'],
                         request['back'], request['clipped'])
        self.plan.refused = request.get('refused', request['back'])
        self.plan.given, self.plan.measured = grid, request.get('measured')
        backed_off = self.cfg.goal_side_timer and self.plan.refused > 0.0
        if request['goal_id'] == self.goal_id and backed_off:
            # goal_side_timer: a path to a back-off target, followed, but the goal's no-path time and fail count go on
            self.had_path = True
            self.reason = 'short_of_goal'
            self.successes_at_back += 1
            if self.successes_at_back >= self.cfg.probe_every:
                self.back = max(0.0, self.plan.refused - self.cfg.backoff_step_m)
                self.successes_at_back = 0
            else:
                self.back = self.plan.refused
        elif request['goal_id'] == self.goal_id:
            if self.cfg.goal_side_timer:
                self.goal_side_t = t
                if request.get('robot') is not None and self.goal is not None:
                    self.goal_side_dist = _dist(request['robot'], self.goal)
            self.no_path_since, self.fails, self.rounds = None, 0, 0
            self.had_path = True
            self._unreachable_counted = False
            self.reason = 'ok' if request['back'] <= 0.0 and not request['clipped'] else \
                ('clipped' if request['back'] <= 0.0 else 'short_of_goal')
            refused = request.get('refused', request['back'])
            if refused > 0.0:
                self.successes_at_back += 1
                if self.successes_at_back >= self.cfg.probe_every:
                    self.back = max(0.0, refused - self.cfg.backoff_step_m)
                    self.successes_at_back = 0
                else:
                    self.back = refused
            else:
                self.back, self.successes_at_back = 0.0, 0
        return True

    def check_timeout(self, t):
        """Call regularly: a request that is taking too long is counted as failed (its answer is dropped)."""
        r = self.inflight
        if r is not None and not r['timed_out'] and t - r['t'] > self.cfg.call_timeout_s:
            r['timed_out'], r['timeout_at'] = True, t
            self.timeouts += 1
            if r['goal_id'] == self.goal_id:
                self._failed(t, 'timeout', back=r['back'])
            return True
        if r is not None and r['timed_out'] and t - r['timeout_at'] > self.cfg.call_timeout_s:
            # The planner still has not answered and no other call can be made (one at a time): it goes on
            # counting as a failure, for whatever goal there is now, so that a planner that hangs is reported
            # as UNREACHABLE (timeout) and not as PLANNING for ever.
            r['timeout_at'] = t
            if self.goal_fresh(t):
                self._failed(t, 'timeout')
            return True
        return False

    def _failed(self, t, reason, back=None, exhausted=False, far=False):
        self.reason = reason
        self.last_fail = reason
        self.fails += 1
        self.successes_at_back = 0
        if reason != 'no_solution' or exhausted:
            self.no_solution_run = 0
        if self.no_path_since is None and not self.plan_current(t):
            self.no_path_since = t
        if exhausted:
            self.rounds += 1
            self.back = 0.0
            self.patient = self.cfg.goal_retry_calls if self.goal_no_solution else 0
            self.goal_no_solution = False
            if self.patient > 0:
                self.next_plan = min(self.next_plan, t + 0.1)
        elif self.patient > 0:
            # The far target, again and again: ART keeps what it has checked for one target and finds the long
            # way round an obstacle (or a place closed after the robot was stuck) after several calls.
            self.patient = self.patient - 1 if reason == 'no_solution' else 0
            self.back = 0.0
            self.next_plan = min(self.next_plan, t + 0.1)
        elif back is not None and reason in REFUSED:
            self.back = back + self.cfg.backoff_step_m     # next: a target nearer to the robot
            if not self.unreachable(t):
                # at once: ART refuses a goal in a fraction of plan_time, and a waypoint at the edge of the ground
                # the LiDAR has seen is refused at every new goal (while UNREACHABLE: every retry_period_s)
                self.next_plan = min(self.next_plan, t + 0.1)
        elif reason == 'no_solution':
            # ART ran out of time and goes on from what it has checked: the same target again, at once, also
            # while UNREACHABLE (a call takes the time ART's background checking would use anyway). After
            # no_solution_tries such answers the next target is nearer to the robot: a path to a nearer point
            # keeps the robot walking, and the far target is tried again from there (probe_every, next round).
            self.no_solution_run += 1
            if back is not None and (back <= 0.0 or far):
                self.goal_no_solution = True
            if back is not None and 0 < self.cfg.no_solution_tries <= self.no_solution_run:
                self.back = back + self.cfg.no_solution_step_m
                self.no_solution_run = 0
            self.next_plan = min(self.next_plan, t + 0.1)

    # ------------------------------------------------------------------- state
    def unreachable(self, t):
        if self.cfg.goal_side_timer:
            # the no-path time runs from the newest goal-side path or progress; a back-off path does not stop it
            if self.goal_side_t is None or (self.plan_current(t) and getattr(self.plan, 'refused', 0.0) <= 0.0):
                return False
            if self.last_fail == NO_VALID_GOAL:
                return self.fails >= self.cfg.min_fails
            limit = self.cfg.no_solution_s if self.last_fail == 'no_solution' else self.cfg.unreachable_s
            return t - self.goal_side_t >= limit and self.fails >= self.cfg.min_fails
        if self.no_path_since is None or self.plan_current(t):
            return False
        if self.reason == NO_VALID_GOAL:
            return self.fails >= self.cfg.min_fails      # ART said so itself: report at once
        limit = self.cfg.no_solution_s if self.reason == 'no_solution' else self.cfg.unreachable_s
        return t - self.no_path_since >= limit and self.fails >= self.cfg.min_fails

    def look_bearing(self, t, pose):
        """Where to turn while there is no path: the bearing of the goal in the body frame (pose: x, y, yaw), or
        None. For a LiDAR that looks forward only: ART plans on ground that was seen, so a goal beside or behind
        the robot has no path until the robot has looked there. Turns from look_start_rad down to look_stop_rad,
        only after ART (or the known-ground test) has failed for this goal and never under a stop."""
        if pose is None or not self.goal_fresh(t) or self.reached(pose) or self.stop >= 1 or \
                self.plan_valid(t) or self.fails < 1:
            self.looking = False
            return None
        error = math.atan2(self.goal[1] - pose[1], self.goal[0] - pose[0]) - pose[2]
        error = math.atan2(math.sin(error), math.cos(error))
        self.looking = abs(error) > (self.cfg.look_stop_rad if self.looking else self.cfg.look_start_rad)
        return error if self.looking else None

    def update(self, t):
        """Bookkeeping that depends on time only; call before state()."""
        if self.goal is not None and self.no_path_since is None and not self.plan_current(t) and self.goal_fresh(t):
            self.no_path_since = t
        if self.goal_fresh(t) and self.unreachable(t) and not self._unreachable_counted:
            self._unreachable_counted = True
            self.rejected_goals += 1

    def state(self, t, robot):
        """(state, reason). HOLD (the stop arbiter holds the robot) hides PLANNING / FOLLOWING / UNREACHABLE; the
        status carries them as the fields path_valid and unreachable."""
        if robot is None:
            return 'IDLE', 'no_odometry'
        if not self.goal_fresh(t):
            return 'IDLE', 'no_goal' if self.goal is None else 'goal_timeout'
        if self.reached(robot):
            return 'REACHED', 'ok'
        if self.stop >= 1:
            return 'HOLD', 'stop_%d' % self.stop
        if self.cfg.goal_side_timer and self.plan_current(t) and self.unreachable(t):
            return 'UNREACHABLE', self.last_fail or self.reason     # walking a back-off path past the limit
        if self.plan_current(t):
            p = self.plan      # what the path is: to the goal, to the window's edge, to a target short of the goal
            return 'FOLLOWING', 'short_of_goal' if p.back > 0.0 else 'clipped' if p.clipped else 'ok'
        if self.unreachable(t):
            return 'UNREACHABLE', self.reason
        return 'PLANNING', (self.reason if self.fails else 'path_expired' if self.had_path else 'first_plan')

    def status(self, t, robot):
        state, reason = self.state(t, robot)
        p = self.plan if self.plan_valid(t) else None
        out = {
            'state': state, 'reason': reason, 'stamp': round(t, 3),
            'goal': [round(v, 3) for v in self.goal] if self.goal is not None else None,
            'goal_id': self.goal_id,
            'goal_since': round(self.goal_since, 3) if self.goal_since is not None else None,
            'goal_distance_m': round(_dist(robot, self.goal), 2) if robot is not None and self.goal is not None else None,
            'path_valid': p is not None,
            'path_goal_id': p.goal_id if p is not None else None,
            'path_age_s': round(t - p.stamp, 2) if p is not None else None,
            'target': [round(v, 3) for v in p.target] if p is not None else None,
            'short_of_goal_m': round(p.back, 2) if p is not None else None,
            'clipped': bool(p.clipped) if p is not None else None,
            'unreachable': bool(self.goal_fresh(t) and self.unreachable(t)),
            'no_path_s': round(t - self.no_path_since, 2) if self.no_path_since is not None else 0.0,
            'fails': self.fails, 'last_failure': self.reason if self.fails else None,
            'stop': self.stop, 'looking': bool(self.looking), 'stuck_events': self.stuck_events,
            'blocked_places': len(set(b[4] for b in self.blocks)),
            'blocks': [[round(b[0], 2), round(b[1], 2), round(b[2], 2), b[4], b[5]] for b in self.blocks],
            'slope_events': self.slope_events,
            'path_roll_deg': self.path_roll_deg, 'path_climb_deg': self.path_climb_deg,
            'last_call_s': round(self.last_call_s, 3) if self.last_call_s is not None else None,
            'calls': self.calls, 'timeouts': self.timeouts, 'rejected_goals': self.rejected_goals,
        }
        return out


# ---------------------------------------------------------------- refusals (logging only)
def refusal_crop(grid, seen, target, half_m=2.0):
    """The adapter's map round a target ART refused, small enough to keep one per refusal: the conditioned
    elevation (what ART gets) and the measured one (seen: without the ground assumed under the robot) over a square
    of half side half_m round target, float16 with NaN where unknown. Returns a dict for np.savez_compressed, or
    None without a map or when the target is off the map."""
    ij = grid.index(target[0], target[1]) if grid is not None else None
    if ij is None:
        return None
    i, j = ij
    k = int(math.ceil(half_m / grid.res))
    i0, i1, j0, j1 = max(0, i - k), min(grid.nx, i + k + 1), max(0, j - k), min(grid.ny, j + k + 1)
    if i0 >= i1 or j0 >= j1:
        return None
    out = dict(res=np.float32(grid.res), x0=np.float64(grid.x0 + i0 * grid.res), y0=np.float64(grid.y0 + j0 * grid.res),
               target=np.array(target[:2], dtype=np.float64), z=grid.z[i0:i1, j0:j1].astype(np.float16))
    if seen is not None and seen.z.shape == grid.z.shape:
        out['seen'] = seen.z[i0:i1, j0:j1].astype(np.float16)
    return out


def map_signature(z):
    """What says that a height map (the raw grid, before condition_map) changed: (measured cells, sum of their
    heights to the cm). Moving the map window with the robot keeps both while no cell leaves it; any new
    measurement changes the count or a height."""
    finite = np.isfinite(z)
    return int(finite.sum()), round(float(z[finite].sum()), 2) if finite.any() else 0.0


class MapStaleWatch:
    """SKID_ART_MAP_STALE: the height map has not changed (map_signature) for stale_s while the robot moved at least
    move_m or turned turn_rad since the last change. GY0ilI robot2: art_height_mapping lost the TF base_link ->
    velodyne at the tbai restart (623.8 s) and published the same map to the end (910 measured cells over 735-864 s
    while the robot walked); the adapter reported no_known_ground for goals 0.6-6 m away.
    update(t, signature, pose (x, y, yaw) or None) -> 'stale' when the map becomes stale, 'fresh' when a stale map
    changes again, else None; stale: the present state. A standing robot's map does not become stale (it may well
    not change)."""

    def __init__(self, stale_s=10.0, move_m=0.5, turn_rad=0.5):
        self.stale_s, self.move_m, self.turn_rad = stale_s, move_m, turn_rad
        self.signature, self.since, self.pose0 = None, None, None
        self.stale = False
        self.moved = False

    def update(self, t, signature, pose):
        if signature is None:
            return None
        if signature != self.signature:
            self.signature, self.since, self.pose0, self.moved = signature, t, pose, False
            if self.stale:
                self.stale = False
                return 'fresh'
            return None
        if self.pose0 is None:
            self.pose0 = pose
        elif pose is not None and not self.moved:
            turn = math.atan2(math.sin(pose[2] - self.pose0[2]), math.cos(pose[2] - self.pose0[2]))
            self.moved = math.hypot(pose[0] - self.pose0[0], pose[1] - self.pose0[1]) >= self.move_m or \
                abs(turn) >= self.turn_rad
        if not self.stale and self.moved and t - self.since >= self.stale_s:
            self.stale = True
            return 'stale'
        return None

    def unchanged_s(self, t):
        return None if self.since is None else t - self.since


class RateLimit:
    """At most one event per period_s (0: never)."""

    def __init__(self, period_s):
        self.period_s, self.last = float(period_s), None

    def __call__(self, t):
        if self.period_s <= 0.0 or (self.last is not None and t - self.last < self.period_s):
            return False
        self.last = t
        return True


def parse_goal_check(line):
    """ART's goal-check line ("art_goal_check {json}", art_planner patch goal_check.h, rosout) as a dict, else
    None. Keys: goal [x, y, z, yaw], inside, body_ok, feet (4 x ok, cells, unknown, masked), samples,
    samples_body_fail, samples_feet_fail, samples_ok."""
    import json
    k = line.find('art_goal_check {')
    if k < 0:
        return None
    text = line[k + len('art_goal_check '):]
    try:
        obj, _ = json.JSONDecoder().raw_decode(text)
    except ValueError:
        return None
    return obj if isinstance(obj, dict) and 'body_ok' in obj and 'feet' in obj else None
