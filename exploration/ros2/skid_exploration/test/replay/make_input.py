#!/usr/bin/env python3
"""The odometry backends' recorded input, as files both replay drivers read (needs ROS 1's rosbag; run it once).

  make_input.py <robot2_sensors.bag> <out dir> [--robot robot2] [--settle 3]
Reads the raw cloud and IMU of a recorded run and applies fastlio_cloud_filter's rules with tools/lio_check (cloud_io.py:
no-return, non-finite and self-filter points; prep.py: the standstill gate that opens both streams). Writes
  imu.npy     n x 7 float64: gyro xyz, specific force xyz, 0          imu_t.npy  stamps, int64 ns
  points.npy  N x 4 float32: x y z intensity of all scans                scans.npy  stamp ns, first point, points
  gt.npy      the simulator's pose of the LiDAR/IMU frame: t s, xyz, quaternion xyzw (for the error only, never an input)
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)),
                                               '..', '..', '..', '..', 'tools', 'lio_check')))
from cloud_io import filtered  # noqa: E402
from lio_common import SENSOR, gt_lidar, load_gt, read_messages  # noqa: E402
from prep import gate  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--robot', default='robot2')
    ap.add_argument('--settle', type=float, default=3.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    imu_topic, cloud_topic = '/%s/imu/data' % a.robot, '/%s/velodyne_points' % a.robot
    t0 = gate(a.bag, imu_topic, cloud_topic, a.settle)
    imu_t, imu, scans, points, n = [], [], [], [], 0
    for topic, m, _ in read_messages(a.bag, [imu_topic, cloud_topic]):
        if m.header.stamp.to_sec() < t0:
            continue
        if topic == imu_topic:
            g, f = m.angular_velocity, m.linear_acceleration
            imu_t.append(m.header.stamp.to_nsec())
            imu.append([g.x, g.y, g.z, f.x, f.y, f.z, 0.0])
        else:
            pts, inten = filtered(m, a.robot, SENSOR[a.robot])
            if len(pts):
                points.append(np.hstack([pts.astype(np.float32), inten.astype(np.float32)[:, None]]))
                scans.append([m.header.stamp.to_nsec(), n, len(pts)])
                n += len(pts)
    np.save(os.path.join(a.out, 'imu_t.npy'), np.array(imu_t, dtype=np.int64))
    np.save(os.path.join(a.out, 'imu.npy'), np.array(imu))
    np.save(os.path.join(a.out, 'scans.npy'), np.array(scans, dtype=np.int64))
    np.save(os.path.join(a.out, 'points.npy'), np.vstack(points))
    from_matrix = getattr(Rotation, 'from_matrix', None) or Rotation.from_dcm   # SciPy < 1.4 (Ubuntu 20.04)
    t, p, R = gt_lidar(load_gt(a.bag, a.robot), a.robot)
    np.save(os.path.join(a.out, 'gt.npy'), np.column_stack([t, p, from_matrix(R).as_quat()]))
    print('gate %.3f s, %d scans, %d IMU samples, %.1f points/scan' % (t0, len(scans), len(imu_t), n / len(scans)))


if __name__ == '__main__':
    main()
