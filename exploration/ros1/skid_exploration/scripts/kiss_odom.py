#!/usr/bin/env python3
"""KISS-ICP LiDAR odometry (pip kiss-icp==1.3.0) on the gated cloud /<robot>/fastlio/points (SKID_LIO_BACKEND=kissicp).

The cloud is already filtered and in the level LiDAR reference <robot>/velodyne (fastlio_cloud_filter), so the output
is that frame's pose relative to its first scan, stamped with the scan stamp. No de-skew: Gazebo's ray sensors
capture a scan at one simulated instant. One parameter set per sensor type (~sensor: os1 | avia | mid360), the same
as the offline check (exploration/tools/lio_check/kiss_run.py). The kiss-icp package comes from SKID_KISS_PYTHONPATH.
"""
import time
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP

PARAMS = {"os1": dict(min_range=1.0, max_range=100.0),
          "avia": dict(min_range=0.5, max_range=100.0),
          "mid360": dict(min_range=0.8, max_range=100.0)}

rospy.init_node("kiss_odom")
sensor = rospy.get_param("~sensor")
cfg = KISSConfig()
cfg.data.deskew = False
cfg.data.min_range = PARAMS[sensor]["min_range"]; cfg.data.max_range = PARAMS[sensor]["max_range"]
cfg.mapping.voxel_size = cfg.data.max_range / 100.0
cfg.registration.max_num_threads = 1
odo = KissICP(cfg)
pub = rospy.Publisher(rospy.get_param("~odometry_topic"), Odometry, queue_size=20)
cpu = [0.0, 0]


def quat(R):
    """Rotation matrix -> (x, y, z, w); no scipy (kiss-icp brings its own numpy)."""
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    n = np.sqrt(x * x + y * y + z * z + w * w)
    return x / n, y / n, z / n, w / n


def on_cloud(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    buf = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
    pts = np.stack([buf[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in ("x", "y", "z")], 1)
    pts = pts[np.all(np.isfinite(pts), 1)].astype(np.float64)
    c0 = time.process_time()
    odo.register_frame(pts, np.zeros(len(pts)))
    cpu[0] += time.process_time() - c0; cpu[1] += 1
    if cpu[1] % 600 == 0:
        rospy.loginfo("kiss_odom %s: %d scans, %.1f ms CPU per scan", rospy.get_namespace(), cpu[1], 1e3 * cpu[0] / cpu[1])
    T = odo.last_pose
    o = Odometry()
    o.header.stamp = m.header.stamp; o.header.frame_id = "camera_init"; o.child_frame_id = "body"
    o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = T[:3, 3]
    q = quat(T[:3, :3])
    o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
    pub.publish(o)


rospy.Subscriber(rospy.get_param("~cloud_topic"), PointCloud2, on_cloud, queue_size=5)
rospy.spin()
