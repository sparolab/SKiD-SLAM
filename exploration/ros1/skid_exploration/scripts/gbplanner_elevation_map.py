#!/usr/bin/env python3
"""Elevation map for GBPlanner 3's ground mode (SKID_PLANNER=gbplanner|cute), one per robot.

GBPlanner 3 projects every sample and every edge point of a ground robot onto the
"elevation" layer of a grid map it reads on "elevation_map"; without it nothing can be
planned. This node builds that map in the robot's own frame (<robot>/map) from AEDE's
terrain_map_ext, which terrainAnalysisExt already publishes for the local planner:
points connected to the terrain the robot stands on (ceilings removed), each with its
height above the local terrain estimate as intensity. Points within ground_band_m of that
estimate are ground; a cell's elevation is their mean height.

The LiDAR never sees the ground under the robot (OS1: nearer than 1.8 m; the forward Avia:
anywhere but ahead). The robot stands there, so cells never measured within
footprint_radius_m of it get the ground height at the robot (LiDAR height - sensor_height_m);
without this GBPlanner cannot leave the root vertex. Single empty cells between measured
ones are filled from their neighbours.
"""
import threading

import numpy as np
import rospy
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


def fill_holes(elevation, iterations=3):
    """Empty cells with at least two measured 8-neighbours get the neighbours' mean."""
    for _ in range(iterations):
        valid = np.isfinite(elevation)
        z = np.pad(np.where(valid, elevation, 0.0), 1)
        w = np.pad(valid.astype(np.float32), 1)
        n, m = z.shape
        total = sum(z[1 + i:n - 1 + i, 1 + j:m - 1 + j] for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j)
        count = sum(w[1 + i:n - 1 + i, 1 + j:m - 1 + j] for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j)
        fill = ~valid & (count >= 2)
        elevation[fill] = total[fill] / count[fill]
    return elevation


class ElevationMap:
    def __init__(self):
        gp = rospy.get_param
        self.frame = gp('~frame_id')
        self.res = float(gp('~resolution_m', 0.4))
        self.half = float(gp('~half_size_m', 25.0))
        self.extent = float(gp('~extent_m', 300.0))
        self.band = float(gp('~ground_band_m', 0.15))
        self.sensor_height = float(gp('~sensor_height_m'))
        self.foot = float(gp('~footprint_radius_m', 1.5))
        self.cloud_period = 1.0 / float(gp('~cloud_rate_hz', 2.0))
        self.n = int(round(2.0 * self.extent / self.res))    # accumulation grid; cell (0, 0) is at (-extent, -extent)
        self.total = np.zeros((self.n, self.n), np.float32)
        self.count = np.zeros((self.n, self.n), np.int32)
        self.ground = np.full((self.n, self.n), np.nan, np.float32)   # footprint fill for cells never measured
        self.pose = None
        self.last_cloud = None
        self.lock = threading.Lock()
        self.pub = rospy.Publisher('gbplanner/elevation_map', GridMap, queue_size=1)
        rospy.Subscriber(gp('~odometry_topic'), Odometry, self.on_odom, queue_size=2, tcp_nodelay=True)
        rospy.Subscriber(gp('~cloud_topic'), PointCloud2, self.on_cloud, queue_size=1, buff_size=1 << 26)
        rospy.Timer(rospy.Duration(1.0 / float(gp('~publish_rate_hz', 2.0))), self.publish)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if not (np.isfinite(p.x) and np.isfinite(p.y) and np.isfinite(p.z)):
            return
        first = self.pose is None
        if not first and abs(p.x - self.pose[0]) + abs(p.y - self.pose[1]) < 0.5 * self.res:
            self.pose = (self.pose[0], self.pose[1], p.z)
            return
        self.pose = (p.x, p.y, p.z)
        ci, cj = int((p.x + self.extent) / self.res), int((p.y + self.extent) / self.res)
        k = int(np.ceil(self.foot / self.res))
        ii, jj = np.mgrid[ci - k:ci + k + 1, cj - k:cj + k + 1]
        ok = ((ii - ci) ** 2 + (jj - cj) ** 2 <= k * k) & (ii >= 0) & (jj >= 0) & (ii < self.n) & (jj < self.n)
        ii, jj = ii[ok], jj[ok]
        with self.lock:
            old = self.ground[ii, jj]
            self.ground[ii, jj] = np.where(np.isfinite(old), old, p.z - self.sensor_height)

    def on_cloud(self, msg):
        stamp = msg.header.stamp
        if self.last_cloud is not None and 0.0 <= (stamp - self.last_cloud).to_sec() < self.cloud_period:
            return
        self.last_cloud = stamp
        offsets = {f.name: f.offset for f in msg.fields}
        if not all(name in offsets for name in ('x', 'y', 'z', 'intensity')) or msg.point_step == 0:
            rospy.logwarn_throttle(10.0, 'elevation map: cloud without x/y/z/intensity')
            return
        dtype = np.dtype({'names': ['x', 'y', 'z', 'i'], 'formats': ['<f4'] * 4, 'itemsize': msg.point_step,
                          'offsets': [offsets['x'], offsets['y'], offsets['z'], offsets['intensity']]})
        a = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)
        keep = np.isfinite(a['x']) & np.isfinite(a['y']) & np.isfinite(a['z']) & (np.abs(a['i']) <= self.band)
        x, y, z = a['x'][keep], a['y'][keep], a['z'][keep]
        i = np.floor((x + self.extent) / self.res).astype(np.int64)
        j = np.floor((y + self.extent) / self.res).astype(np.int64)
        ok = (i >= 0) & (j >= 0) & (i < self.n) & (j < self.n)
        if not ok.any():
            return
        # One value per cell and message (the cell mean), so dense regions do not outweigh later looks.
        flat = i[ok] * self.n + j[ok]
        cells, inverse = np.unique(flat, return_inverse=True)
        mean = np.bincount(inverse, weights=z[ok]) / np.bincount(inverse)
        with self.lock:
            self.total.flat[cells] += mean.astype(np.float32)
            self.count.flat[cells] += 1

    def publish(self, _event):
        if self.pose is None:
            return
        try:
            self.pub.publish(self.window())
        except Exception as error:
            rospy.logerr_throttle(5.0, 'elevation map: %s' % error)

    def window(self):
        res, n = self.res, int(round(2.0 * self.half / self.res))
        cx, cy = round(self.pose[0] / res) * res, round(self.pose[1] / res) * res
        i0 = int(round((cx - self.half + self.extent) / res))
        j0 = int(round((cy - self.half + self.extent) / res))
        elevation = np.full((n, n), np.nan, np.float32)
        a0, b0, a1, b1 = max(i0, 0), max(j0, 0), min(i0 + n, self.n), min(j0 + n, self.n)
        if a1 > a0 and b1 > b0:
            with self.lock:
                count = self.count[a0:a1, b0:b1]
                part = np.where(count > 0, self.total[a0:a1, b0:b1] / np.maximum(count, 1), self.ground[a0:a1, b0:b1])
            elevation[a0 - i0:a1 - i0, b0 - j0:b1 - j0] = part
        elevation = fill_holes(elevation)
        out = GridMap()
        out.info.header.stamp, out.info.header.frame_id = rospy.Time.now(), self.frame
        out.info.resolution, out.info.length_x, out.info.length_y = res, n * res, n * res
        # Cell (a, b) of the window is centred at (cx - half + (a + 0.5) res, ...).
        out.info.pose.position.x, out.info.pose.position.y = cx, cy
        out.info.pose.orientation.w = 1.0
        out.layers, out.basic_layers = ['elevation'], ['elevation']
        data = Float32MultiArray()
        data.layout.dim = [MultiArrayDimension(label='column_index', size=n, stride=n * n),
                           MultiArrayDimension(label='row_index', size=n, stride=n)]
        # grid_map: index (0, 0) is the +x, +y corner, stored column-major.
        data.data = elevation[::-1, ::-1].T.ravel().tolist()
        out.data = [data]
        return out


if __name__ == '__main__':
    rospy.init_node('gbplanner_elevation_map')
    ElevationMap()
    rospy.spin()
