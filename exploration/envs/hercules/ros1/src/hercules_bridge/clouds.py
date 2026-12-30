"""Point clouds with the byte layouts the Gazebo sensors publish (no ROS types here: plain field tables and numpy buffers).

os1        velodyne_gazebo_plugins (Scout, Husky): x y z intensity ring time, 22 bytes; column after column (azimuth -pi .. pi),
           ring 0 = lowest beam first; rays without a return are left out; time = 0 for every point.
livox      livox_laser_simulation, pointcloud2 (ANYmal): x y z only, rays without a return left out.
livox_raw  the same plugin with raw_beam_status (drone): x y z intensity beam_status, every ray; beam_status 1 = hit,
           2 = no return, the point then lies at the maximum range.
All points of a scan belong to one instant, the header stamp."""
import numpy as np

from .frames import flip

F32, U16, U8 = 7, 4, 2     # sensor_msgs/PointField datatypes
LAYOUT = {
    'os1': (np.dtype(dict(names=['x', 'y', 'z', 'intensity', 'ring', 'time'], formats=['<f4'] * 4 + ['<u2', '<f4'], offsets=[0, 4, 8, 12, 16, 18], itemsize=22)),
            [('x', 0, F32), ('y', 4, F32), ('z', 8, F32), ('intensity', 12, F32), ('ring', 16, U16), ('time', 18, F32)]),
    'livox': (np.dtype(dict(names=['x', 'y', 'z'], formats=['<f4'] * 3, offsets=[0, 4, 8], itemsize=12)), [('x', 0, F32), ('y', 4, F32), ('z', 8, F32)]),
    'livox_raw': (np.dtype(dict(names=['x', 'y', 'z', 'intensity', 'beam_status'], formats=['<f4'] * 4 + ['u1'], offsets=[0, 4, 8, 12, 16], itemsize=17)),
                  [('x', 0, F32), ('y', 4, F32), ('z', 8, F32), ('intensity', 12, F32), ('beam_status', 16, U8)])}


class Pattern:
    """Ray directions of one LiDAR (forward-left-up) from its channel and column numbers. Column 0 = azimuth -180 deg and the
    azimuth rises counter-clockwise seen from above, as in our axes (HerculesHub.cpp; INTERFACE.md does not give the direction)."""

    def __init__(self, channels, columns, elev_min_deg, elev_max_deg, range_m):
        self.channels, self.columns, self.range = int(channels), int(columns), float(range_m)
        el = np.radians(np.linspace(elev_min_deg, elev_max_deg, self.channels))[None, :]
        az = np.radians(-180.0 + 360.0 * np.arange(self.columns) / self.columns)[:, None]
        self.directions = np.stack(np.broadcast_arrays(np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)), -1).astype(np.float32)

    def error(self, xyz, channel, column):
        """Largest distance between measured directions (our axes) and the table."""
        if not len(xyz):
            return 0.0
        u = xyz / np.linalg.norm(xyz, axis=1, keepdims=True)
        return float(np.abs(u - self.directions[column, channel]).max())


def upper(xyz, channel, column, first):
    """The returns of the channels from `first` on, numbered from 0"""
    keep = channel >= first
    return xyz[keep], channel[keep] - first, column[keep]


def build(kind, xyz_sim, channel, column, pattern, inverted=False):
    """bytes of the cloud in our axes, number of points, is_dense; inverted: in axes turned by pi about x"""
    dtype, _ = LAYOUT[kind]
    xyz = flip(xyz_sim)
    if kind == 'livox_raw':
        ray = pattern.directions * pattern.range
        status = np.full((pattern.columns, pattern.channels), 2, np.uint8)
        ray = ray.copy()
        ray[column, channel] = xyz
        status[column, channel] = 1
        out = np.zeros(ray.shape[0] * ray.shape[1], dtype)
        ray = ray.reshape(-1, 3)
        out['beam_status'] = status.reshape(-1)
        out['x'], out['y'], out['z'] = ray.T * np.float32([[1], [-1], [-1]]) if inverted else ray.T
        return out.tobytes(), len(out), False
    order = np.lexsort((channel, column))          # azimuth rising in our axes, then lowest beam first
    out = np.zeros(len(xyz), dtype)
    out['x'], out['y'], out['z'] = xyz[order].T
    if kind == 'os1':
        out['ring'] = channel[order]
    return out.tobytes(), len(out), True
