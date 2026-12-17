"""Grid maps and point clouds as arrays (no ROS, no Rerun)."""
import numpy as np

from . import colors

# CUTE (gbplanner/travel_map, layer traversability): a cost, 0 = best. CUTE rejects an edge over 0.3 and every
# sample over 0.4 (hexplore_hardware/config/gbplanner/*/cute/heuristic_travel.yaml).
CUTE_TRAVERSABLE = 0.3
CUTE_RISKY = 0.4
# ART Planner (art_planner/map, layer traversability): 1 = traversable.
ART_TRAVERSABLE = 0.7
ART_RISKY = 0.3


def grid_cells(resolution, length_x, length_y, position_xy, start_index, layer):
    """Cell centres (n, 2) and values (n,) of one grid_map layer.

    `layer` is the layer's matrix as stored: rows along x, columns along y, with the circular buffer starting at
    start_index (outer, inner). Cell (0, 0) of the unwrapped buffer is at +x/+y corner, as grid_map has it."""
    rows, cols = layer.shape
    i, j = np.meshgrid(np.arange(rows), np.arange(cols), indexing='ij')
    ui = (i - start_index[0]) % rows
    uj = (j - start_index[1]) % cols
    x = position_xy[0] + 0.5 * length_x - (ui + 0.5) * resolution
    y = position_xy[1] + 0.5 * length_y - (uj + 0.5) * resolution
    return np.stack([x.ravel(), y.ravel()], axis=1), layer.ravel()


def layer_matrix(data, layout_sizes):
    """Float32MultiArray data -> matrix (rows, cols). grid_map writes column-major: dim[0] = columns."""
    cols, rows = layout_sizes[0], layout_sizes[1]
    return np.asarray(data, dtype=np.float32).reshape(cols, rows).T


def classify(values, kind):
    """0 traversable, 1 risky, 2 blocked, -1 unknown."""
    v = np.asarray(values, dtype=float)
    out = np.full(v.shape, -1, dtype=np.int8)
    ok = np.isfinite(v)
    v = np.where(ok, v, 0.0)  # unknown cells: compared as 0, then masked by ok
    if kind == 'cute':
        out[ok & (v <= CUTE_TRAVERSABLE)] = 0
        out[ok & (v > CUTE_TRAVERSABLE) & (v <= CUTE_RISKY)] = 1
        out[ok & (v > CUTE_RISKY)] = 2
    elif kind == 'art':
        out[ok & (v >= ART_TRAVERSABLE)] = 0
        out[ok & (v < ART_TRAVERSABLE) & (v >= ART_RISKY)] = 1
        out[ok & (v < ART_RISKY)] = 2
    else:
        raise ValueError('unknown traversability kind: %s' % kind)
    return out


CLASS_COLORS = np.array([colors.TRAVERSABLE, colors.RISKY, colors.BLOCKED], dtype=np.uint8)


def voxel_downsample(points, size):
    """One point (the centroid) per voxel of `size` m."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    points = points[np.all(np.isfinite(points), axis=1)]
    if len(points) == 0 or size <= 0:
        return points
    keys = np.floor(points / size).astype(np.int64)
    _, inverse_index = np.unique(keys, axis=0, return_inverse=True)
    inverse_index = inverse_index.reshape(-1)
    sums = np.zeros((inverse_index.max() + 1, 3))
    np.add.at(sums, inverse_index, points)
    return sums / np.bincount(inverse_index)[:, None]


class VoxelSet:
    """Voxels already drawn; `new(points)` returns the centres of voxels not drawn before and remembers them."""

    def __init__(self, size):
        self.size = float(size)
        self.keys = set()

    def new(self, points):
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.all(np.isfinite(points), axis=1)]
        if len(points) == 0:
            return points
        keys = np.unique(np.floor(points / self.size).astype(np.int64), axis=0)
        fresh = [k for k in map(tuple, keys) if k not in self.keys]
        self.keys.update(fresh)
        if not fresh:
            return np.zeros((0, 3))
        return (np.array(fresh, dtype=float) + 0.5) * self.size


def cloud_xyz(fields, point_step, data, count):
    """x, y, z (float32 fields) of a PointCloud2 as (n, 3). fields: [(name, offset, datatype)]."""
    offsets = {name: offset for name, offset, datatype in fields if datatype == 7}  # 7 = FLOAT32
    if not all(axis in offsets for axis in 'xyz') or count == 0:
        return np.zeros((0, 3))
    raw = np.frombuffer(data, dtype=np.uint8)[:count * point_step].reshape(count, point_step)
    out = np.empty((count, 3), dtype=np.float32)
    for k, axis in enumerate('xyz'):
        out[:, k] = raw[:, offsets[axis]:offsets[axis] + 4].copy().view(np.float32).ravel()
    return out[np.all(np.isfinite(out), axis=1)]


class HeightMap:
    """Highest point of a scene per square cell (from the vertices of its mesh): keeps a camera out of walls."""

    def __init__(self, vertices, cell=1.0):
        v = np.asarray(vertices, dtype=float).reshape(-1, 3)
        self.cell = float(cell)
        self.origin = v[:, :2].min(axis=0)
        index = np.floor((v[:, :2] - self.origin) / self.cell).astype(int)
        self.top = np.full(index.max(axis=0) + 1, -np.inf)
        np.maximum.at(self.top, (index[:, 0], index[:, 1]), v[:, 2])

    def highest_near(self, x, y, radius):
        """Highest point within `radius` (a square) of (x, y); -inf outside the scene."""
        lo = np.floor((np.array([x, y]) - radius - self.origin) / self.cell).astype(int)
        hi = np.floor((np.array([x, y]) + radius - self.origin) / self.cell).astype(int) + 1
        lo, hi = np.maximum(lo, 0), np.minimum(hi, self.top.shape)
        if (hi <= lo).any():
            return -np.inf
        return float(self.top[lo[0]:hi[0], lo[1]:hi[1]].max())
