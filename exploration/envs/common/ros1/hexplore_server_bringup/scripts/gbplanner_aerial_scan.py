#!/usr/bin/env python3
"""The drone's two Mid-360 for the voxblox map inside GBPlanner 3 (HEX_R<n>_PLANNER=gbplanner on a drone).

A ground robot gives voxblox /<robot>/sensor_scan (hits of its one LiDAR in the sensor frame) and the sensor
pose of each scan. That does not fit the drone:

  - it carries two Mid-360 (lower one inverted, upper one upright); /<robot>/registered_scan and sensor_scan
    hold the lower one only (localisation and the joint map use only that one), which never sees the space
    above the body, and the planner accepts an edge only where the whole body box is known to be free;
  - outdoors most rays of the upper sensor return nothing. The simulated Mid-360 reports them
    (beam_status 2); the flight backend (hexplore_aerial_navigation) clears them up to its 16 m, so the planner's
    map must do the same or the planner sees unknown space where the backend flies and the other way round.

So this node reads the two raw scans (/<robot>/velodyne_points in <robot>/mid360_optical,
/<robot>/mid360_top/points in <robot>/mid360_top_optical; fields x, y, z, beam_status) and the estimator pose
(/<robot>/state_estimation: the level sensor reference at the lower Mid-360, in <robot>/map), and publishes per scan

  gbplanner/pointcloud        the rays as points relative to the ray origin, in the axes of <robot>/map:
                              a hit as measured; a ray without a return as a point miss_range_m away, which is
                              beyond voxblox' max_ray_length_m, so voxblox clears along it and adds no surface
  gbplanner/sensor_transform  the ray origin in <robot>/map (identity rotation), same stamp

Geometry as hexplore_aerial_navigation (mid360_mount.h): lower optical frame = Rx(pi) of the level reference,
same origin; upper optical frame = level axes, 0.40 m above the lower origin. The pose of a scan is interpolated
between the two estimator poses around its stamp (the lower scan has a pose at its own stamp, the upper one not).
voxblox drops a cloud whose stamp is not later than the previous one, so the two streams leave in stamp order.
"""
import collections
import math
import threading

import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField


def rotation(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class AerialScan:
    def __init__(self):
        gp = rospy.get_param
        self.robot = gp('~robot')
        self.frame = gp('~map_frame', self.robot + '/map')
        self.miss_range = float(gp('~miss_range_m', 20.0))     # > voxblox max_ray_length_m
        self.min_range = float(gp('~min_range_m', 0.1))
        self.top_offset = float(gp('~upper_sensor_above_lower_m', 0.40))
        self.max_gap = float(gp('~pose_gap_max_s', 0.25))
        self.max_wait = float(gp('~pose_wait_max_s', 0.5))
        self.stride = max(1, int(gp('~scan_stride', 1)))       # use every n-th scan of each sensor
        self.self_radius = float(gp('~self_radius_m', 0.45))
        self.self_half_height = float(gp('~self_half_height_m', 0.30))
        self.self_returns = 0
        self.lock = threading.Lock()
        self.out_lock = threading.Lock()
        self.poses = collections.deque(maxlen=400)             # (t, position, quaternion)
        self.pending = []                                      # (t, sensor, msg)
        self.count = [0, 0]
        self.sent = [0, 0]
        self.dropped = 0
        self.last_stamp = rospy.Time(0)
        ns = '/' + self.robot
        self.cloud_pub = rospy.Publisher('gbplanner/pointcloud', PointCloud2, queue_size=4)
        self.transform_pub = rospy.Publisher('gbplanner/sensor_transform', TransformStamped, queue_size=20)
        rospy.Subscriber(ns + '/state_estimation', Odometry, self.on_pose, queue_size=50, tcp_nodelay=True)
        rospy.Subscriber(ns + '/velodyne_points', PointCloud2, self.on_scan, callback_args=0, queue_size=2,
                         buff_size=1 << 22)
        rospy.Subscriber(ns + '/mid360_top/points', PointCloud2, self.on_scan, callback_args=1, queue_size=2,
                         buff_size=1 << 22)
        rospy.Timer(rospy.Duration(30.0), self.report)

    def report(self, _event):
        rospy.loginfo('%s gbplanner_aerial_scan: sent lower %d upper %d, dropped %d, own-body returns removed %d',
                      self.robot, self.sent[0], self.sent[1], self.dropped, self.self_returns)

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if msg.header.frame_id != self.frame or not all(math.isfinite(v) for v in values):
            return
        with self.lock:
            t = msg.header.stamp.to_sec()
            if self.poses and t <= self.poses[-1][0]:
                if t < self.poses[-1][0] - 1.0:      # the clock went back (new run): start again
                    self.poses.clear()
                    self.pending = []
                    self.last_stamp = rospy.Time(0)
                else:
                    return
            self.poses.append((t, np.array(values[:3]), np.array(values[3:])))
        self.flush()

    def on_scan(self, msg, sensor):
        self.count[sensor] += 1
        if self.count[sensor] % self.stride:
            return
        expected = self.robot + ('/mid360_top_optical' if sensor else '/mid360_optical')
        if msg.header.frame_id != expected or msg.header.stamp.is_zero():
            return
        with self.lock:
            self.pending.append((msg.header.stamp.to_sec(), sensor, msg))
        self.flush()

    def flush(self):
        with self.out_lock:   # one thread at a time takes and publishes, so the clouds leave in stamp order
            with self.lock:
                ready = self.take_ready()
            self.publish(ready)

    def take_ready(self):
        """Scans whose stamp lies between two estimator poses, in stamp order; too old ones are dropped."""
        if not self.poses or not self.pending:
            return []
        self.pending.sort(key=lambda item: item[0])
        newest = self.poses[-1][0]
        ready, keep = [], []
        for t, sensor, msg in self.pending:
            if t > newest:
                if len(keep) < 6:
                    keep.append((t, sensor, msg))
                else:
                    self.dropped += 1
                continue
            pose = self.pose_at(t)
            if pose is None or newest - t > self.max_wait:
                self.dropped += 1
                continue
            ready.append((sensor, msg, pose))
        self.pending = keep
        return ready

    def pose_at(self, t):
        before = after = None
        for item in reversed(self.poses):
            if item[0] >= t:
                after = item
            else:
                before = item
                break
        if after is None:
            return None
        if after[0] == t or before is None:
            return (after[1], after[2]) if after[0] - t <= 1e-6 else None
        if after[0] - before[0] > self.max_gap:
            return None
        a = (t - before[0]) / (after[0] - before[0])
        q0, q1 = before[2], after[2]
        if float(np.dot(q0, q1)) < 0.0:
            q1 = -q1
        q = (1.0 - a) * q0 + a * q1          # the poses are 0.1 s apart: normalised lerp
        return (1.0 - a) * before[1] + a * after[1], q / np.linalg.norm(q)

    def publish(self, ready):
        for sensor, msg, (position, quaternion) in ready:
            offsets = {field.name: field.offset for field in msg.fields
                       if field.name in ('x', 'y', 'z') and field.datatype == PointField.FLOAT32 or
                       field.name == 'beam_status' and field.datatype == PointField.UINT8}
            if len(offsets) != 4:
                rospy.logwarn_throttle(30.0, '%s gbplanner_aerial_scan: no x, y, z, beam_status in %s' %
                                       (self.robot, msg.header.frame_id))
                continue   # without beam_status a ray without a return cannot be told from a hit
            dtype = np.dtype({'names': ['x', 'y', 'z', 's'], 'formats': ['<f4', '<f4', '<f4', 'u1'],
                              'offsets': [offsets[k] for k in ('x', 'y', 'z', 'beam_status')],
                              'itemsize': msg.point_step})
            raw = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)
            rays = np.stack([raw['x'], raw['y'], raw['z']], axis=1).astype(np.float64)
            status = raw['s']
            rng = np.linalg.norm(rays, axis=1)
            good = np.isfinite(rng) & (rng >= self.min_range) & ((status == 1) | (status == 2))
            rays, status, rng = rays[good], status[good], rng[good]
            if not len(rays):
                continue
            R = rotation(quaternion)
            if sensor == 0:
                rays[:, 1:] *= -1.0                       # Rx(pi): lower optical axes -> level reference axes
                origin = position
            else:
                origin = position + R[:, 2] * self.top_offset
            # Returns from the drone itself (rotor guard, the other sensor's housing), as the flight backend
            # drops them (mid360_mount.h aerialSelfReturn): a cylinder around the body centre, which is half the
            # sensor spacing above the lower sensor and below the upper one.
            body_z = rays[:, 2] + (0.5 if sensor else -0.5) * self.top_offset
            own = (status == 1) & (np.hypot(rays[:, 0], rays[:, 1]) <= self.self_radius) & \
                (np.abs(body_z) <= self.self_half_height)
            if own.any():
                rays, status, rng = rays[~own], status[~own], rng[~own]
                self.self_returns += int(own.sum())
            miss = status == 2
            rays[miss] *= (self.miss_range / rng[miss])[:, None]
            points = (rays @ R.T).astype('<f4')
            stamp = msg.header.stamp
            with self.lock:
                if stamp <= self.last_stamp:
                    if (self.last_stamp - stamp).to_sec() > 0.02:
                        self.dropped += 1
                        continue
                    stamp = self.last_stamp + rospy.Duration(0.002)   # equal stamps of the two sensors
                elif (stamp - self.last_stamp).to_sec() < 0.002:
                    stamp = self.last_stamp + rospy.Duration(0.002)   # voxblox matches the transform within 1 ms
                self.last_stamp = stamp
                self.sent[sensor] += 1
            transform = TransformStamped()
            transform.header.stamp, transform.header.frame_id = stamp, self.frame
            transform.child_frame_id = self.robot + '/gbplanner_scan'
            transform.transform.translation.x, transform.transform.translation.y, \
                transform.transform.translation.z = (float(v) for v in origin)
            transform.transform.rotation.w = 1.0
            cloud = PointCloud2()
            cloud.header.stamp, cloud.header.frame_id = stamp, self.robot + '/gbplanner_scan'
            cloud.height, cloud.width = 1, len(points)
            cloud.fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
                            PointField('z', 8, PointField.FLOAT32, 1)]
            cloud.is_bigendian, cloud.point_step, cloud.row_step = False, 12, 12 * len(points)
            cloud.is_dense, cloud.data = True, points.tobytes()
            self.transform_pub.publish(transform)
            self.cloud_pub.publish(cloud)


if __name__ == '__main__':
    rospy.init_node('gbplanner_aerial_scan')
    AerialScan()
    rospy.spin()
