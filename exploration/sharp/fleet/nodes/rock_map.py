#!/usr/bin/env python3
"""ROS 2 (Jazzy): the robot registers rocks on its map while it explores (rocks.py finds them in the lidar scans).

input_pointcloud (lidar frame, robot body removed), odom (the pose the robot uses), optional travel_map (CUTE's cost, from GSAT
with travel:=gsat) -> rock_map (JSON, latched, on every change), rock_markers (RViz), and `save` (the same JSON as a file).
A view is taken every view_dist m of travel. `cost`: the highest travel cost within the rock's radius when it was last seen;
it is recorded only and decides nothing. mate_topics: odometry topics of the other robots in this robot's frame: they stand up
from the ground like rocks and are left out."""
import json
import os
import sys
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Quaternion
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from rocks import DEFAULTS, RockMap  # noqa: E402


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def cost_at(g, x, y, r):
    """Highest finite traversability cost of grid map g within r m of (x, y); None without one."""
    if g is None or 'traversability' not in g.layers:
        return None
    arr = g.data[g.layers.index('traversability')]
    rows, cols = arr.layout.dim[1].size, arr.layout.dim[0].size   # dims: column_index, row_index
    ur, uc = (np.arange(rows) - g.outer_start_index) % rows, (np.arange(cols) - g.inner_start_index) % cols
    wx = g.info.pose.position.x + g.info.length_x / 2 - (ur + 0.5) * g.info.resolution
    wy = g.info.pose.position.y + g.info.length_y / 2 - (uc + 0.5) * g.info.resolution
    i, j = np.where(abs(wx - x) < r)[0], np.where(abs(wy - y) < r)[0]
    if not len(i) or not len(j):
        return None
    a = np.array(arr.data, np.float32).reshape(cols, rows).T[np.ix_(i, j)]
    a = a[np.isfinite(a) & (np.hypot(wx[i][:, None] - x, wy[j][None, :] - y) < r)]
    return float(a.max()) if len(a) else None


class RockMapNode(Node):
    def __init__(self):
        super().__init__('rock_map')
        gp = lambda n, d: self.declare_parameter(n, d).value
        self.map = RockMap(**{k: gp(k, v) for k, v in DEFAULTS.items()})
        self.lidar = np.array(gp('lidar_xyz', [0.45, 0.25, 2.2]))   # lidar in the body odom describes
        self.lidar_R = quat_to_R(Quaternion(**dict(zip('xyzw', map(float, gp('lidar_quat', [0.0, 0.0, 0.0, 1.0]))))))   # its rotation there
        self.view_dist, self.save = gp('view_dist', 1.0), gp('save', '')
        self.scans = deque(maxlen=30)                               # scans that wait for their pose
        self.odom, self.last, self.travel, self.frame, self.mates = deque(maxlen=200), None, None, 'world', {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, 'rock_map', latched)
        self.markers = self.create_publisher(MarkerArray, 'rock_markers', latched)
        self.create_subscription(Odometry, 'odom', self.on_odom, 50)
        self.create_subscription(GridMap, 'travel_map', lambda m: setattr(self, 'travel', m), 1)
        for t in [t for t in gp('mate_topics', '').split(',') if t]:
            self.create_subscription(Odometry, t, lambda m, t=t: self.mates.__setitem__(
                t, (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
        self.create_subscription(PointCloud2, 'input_pointcloud', self.on_cloud, qos_profile_sensor_data)

    def on_odom(self, m):
        self.odom.append((Time.from_msg(m.header.stamp).nanoseconds, m.pose.pose))
        self.frame = m.header.frame_id or self.frame
        self.drain()

    def on_cloud(self, m):
        self.scans.append(m)
        self.drain()

    def drain(self):
        """Scans in their order, each once the pose of its stamp is there: an odometry made from the scan comes after it."""
        while self.scans and self.odom:
            ns = Time.from_msg(self.scans[0].header.stamp).nanoseconds
            if self.odom[-1][0] < ns - 1_000_000:       # 1 ms: the odometry's stamps can be a rounding error earlier
                return
            self.take(self.scans.popleft(), ns)

    def take(self, m, ns):
        t, pose = min(self.odom, key=lambda o: abs(o[0] - ns))
        p = np.array([pose.position.x, pose.position.y, pose.position.z])
        if abs(t - ns) > 50_000_000 or (self.last is not None and np.hypot(*(p - self.last)[:2]) < self.view_dist):
            return
        self.last = p
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)[:, :12].copy().view(np.float32)   # x, y, z first
        a = a[np.isfinite(a).all(1)].astype(np.float64) @ self.lidar_R.T + self.lidar
        a = a[np.hypot(a[:, 0], a[:, 1]) < 18.0] @ quat_to_R(pose.orientation).T
        for r in self.map.add_view(a, p, self.mates.values(), ns * 1e-9):
            r['cost'] = cost_at(self.travel, r['x'], r['y'], max(r['width'] / 2, 0.5))
        self.publish()

    def publish(self):
        rocks = self.map.registered()
        text = json.dumps(dict(frame=self.frame, rocks=[{k: round(v, 3) if isinstance(v, float) else v for k, v in r.items()}
                                                        for r in rocks]))
        self.pub.publish(String(data=text))
        if self.save:
            with open(self.save + '.part', 'w') as f:
                f.write(text + '\n')
            os.replace(self.save + '.part', self.save)
        out = MarkerArray()
        for r in rocks:
            k = Marker(ns='rocks', id=r['id'], type=Marker.CYLINDER, action=Marker.ADD)
            k.header.frame_id = self.frame
            k.pose.position.x, k.pose.position.y, k.pose.position.z = r['x'], r['y'], float(self.last[2]) + r['height'] / 2
            k.pose.orientation.w = 1.0
            k.scale.x = k.scale.y = max(r['width'], 0.3)
            k.scale.z = r['height']
            k.color.r, k.color.g, k.color.b, k.color.a = 0.15, 0.49, 0.88, 0.6
            out.markers.append(k)
        self.markers.publish(out)


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(RockMapNode())
