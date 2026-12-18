#!/usr/bin/env python3
"""Estimated LiDAR(-inertial) odometry -> the interface gt_odom_bridge publishes (SKID_LIO_BACKEND=fastlio|kissicp|kissimu).

Input:  the backend's odometry of the level LiDAR/IMU reference frame (<robot>/velodyne) relative to its first pose
        (FAST-LIO: /Odometry, frame camera_init = first IMU frame; KISS-ICP: kiss_odom.py, first LiDAR frame;
        KISS-IMU: kiss_imu_node.py with ~frame first, the IMU frame at the first scan), and the gated IMU stream
        /<robot>/fastlio/imu (fastlio_cloud_filter opens it only after 1 s of measured stillness).
Output: /<robot>/fastlio/odometry  nav_msgs/Odometry camera_init -> body, the input pose unchanged, the stamp of its
        scan (see Stamps), twist in body axes from consecutive poses (the backends publish none, or their own
        convention);
        /<robot>/fastlio/gravity   gravity in camera_init from the mean of the first gravity_samples gated IMU samples
        (still by the gate), published with every odometry message, before it.
Stamps: the output carries the exact stamp of the gated scan it belongs to. A backend that round-trips the stamp
through float seconds can be 1 ns off (KISS-IMU: rospy.Time.from_sec truncates; about half of the 1 ms Gazebo stamps
come back 1 ns early), and aerial_sensor_bridge pairs scan and odometry by the exact nanosecond. So the adapter keeps
the stamps of the recent gated scans (header only) and snaps an odometry stamp within stamp_snap_s (1 ms, a hundredth
of the scan period) to that scan's stamp; one with no scan that close passes unchanged.
No Gazebo state is read: start pose, gravity and time all come from the robot's own sensors.
The ROS-free part (OdomAdapter) is unit-tested in test/test_lio_odom_adapter.py.
"""
import struct
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation as Rot


class OdomAdapter:
    """Gravity from still IMU samples, and the GT-bridge odometry contract from a backend's pose stream."""

    def __init__(self, gravity_samples=200, stamp_snap_s=1e-3, scan_history=100):
        self.need = int(gravity_samples)
        self.acc = []
        self.gravity = None    # np.array(3), gravity in camera_init (= -mean specific force at rest)
        self.last = None       # (stamp_ns, P, R) of the last accepted pose
        self.snap_ns = int(round(stamp_snap_s * 1e9))
        self.scans = deque(maxlen=int(scan_history))   # stamps (ns) of the recent gated scans
        self.snapped = 0       # odometry stamps moved onto a scan stamp
        self.unmatched = 0     # odometry stamps with no scan within snap_ns (passed unchanged)
        self.reason = ""

    def add_scan_stamp(self, stamp_ns):
        self.scans.append(int(stamp_ns))

    def snap(self, stamp_ns):
        """The stamp of the recent scan nearest to stamp_ns if within snap_ns, else stamp_ns."""
        stamp_ns = int(stamp_ns)
        best = min(self.scans, key=lambda s: abs(s - stamp_ns), default=None)
        if best is not None and abs(best - stamp_ns) <= self.snap_ns:
            if best != stamp_ns:
                self.snapped += 1
            return best
        self.unmatched += 1
        return stamp_ns

    def add_imu(self, acceleration):
        """One gated IMU specific force sample. Returns True once, when gravity becomes fixed."""
        if self.gravity is not None:
            return False
        a = np.asarray(acceleration, dtype=float)
        if a.shape == (3,) and np.all(np.isfinite(a)):
            self.acc.append(a)
        if len(self.acc) >= self.need:
            self.gravity = -np.mean(self.acc, 0)
            return True
        return False

    def add_pose(self, stamp_ns, position, quaternion_xyzw):
        """One backend pose, stamp in integer nanoseconds. Returns None (held / dropped, with the reason in
        self.reason) or a dict with stamp_ns (snapped to its scan), position, quaternion (xyzw, unchanged), linear and
        angular body-frame twist and gravity."""
        if self.gravity is None:
            self.reason = "no_gravity"
            return None
        P = np.asarray(position, dtype=float)
        Q = np.asarray(quaternion_xyzw, dtype=float)
        if not (np.all(np.isfinite(P)) and np.all(np.isfinite(Q)) and abs(np.linalg.norm(Q) - 1) < 0.01):
            self.reason = "non_finite"
            return None
        t = self.snap(stamp_ns)
        R = Rot.from_quat(Q)
        v = np.zeros(3)
        w = np.zeros(3)
        if self.last is not None:
            if t <= self.last[0]:
                self.reason = "stamp_not_increasing"
                return None
            t0, P0, R0 = self.last
            dt = (t - t0) * 1e-9
            v = R.inv().apply(P - P0) / dt
            w = (R0.inv() * R).as_rotvec() / dt
        self.last = (t, P, R)
        self.reason = ""
        return {"stamp_ns": t, "position": P, "quaternion": Q, "linear": v, "angular": w, "gravity": self.gravity.copy()}


def main():
    import rospy
    from rospy.msg import AnyMsg
    from geometry_msgs.msg import Vector3Stamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    rospy.init_node("lio_odom_adapter")
    robot = rospy.get_param("~robot")
    core = OdomAdapter(rospy.get_param("~gravity_samples", 200), rospy.get_param("~stamp_snap_s", 1e-3))
    pub = rospy.Publisher(rospy.get_param("~odometry_topic", "/%s/fastlio/odometry" % robot), Odometry, queue_size=20)
    gpub = rospy.Publisher(rospy.get_param("~gravity_topic", "/%s/fastlio/gravity" % robot), Vector3Stamped,
                           queue_size=20)
    subs = {}

    def on_imu(m):
        a = m.linear_acceleration
        if core.add_imu((a.x, a.y, a.z)):
            rospy.loginfo("lio_odom_adapter %s: gravity %s m/s^2 from %d still IMU samples", robot,
                          np.round(core.gravity, 4), len(core.acc))
            subs["imu"].unregister()

    def on_scan(m):
        # header only: seq, stamp.secs, stamp.nsecs are the first 12 bytes of a serialized PointCloud2
        _, secs, nsecs = struct.unpack_from("<III", m._buff, 0)
        core.add_scan_stamp(secs * 1000000000 + nsecs)

    def on_odom(m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        out = core.add_pose(m.header.stamp.to_nsec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        if out is None:
            if core.reason == "no_gravity":
                rospy.logwarn_throttle(5.0, "lio_odom_adapter %s: odometry before the IMU gravity is fixed; holding", robot)
            elif core.reason == "non_finite":
                rospy.logwarn_throttle(2.0, "lio_odom_adapter %s: non-finite odometry dropped", robot)
            return  # stamp_not_increasing: repeated or regressed stamp, dropped
        if core.unmatched and core.unmatched % 50 == 1:
            rospy.logwarn("lio_odom_adapter %s: %d odometry stamps with no gated scan within %.4f s (passed unchanged)",
                          robot, core.unmatched, core.snap_ns * 1e-9)
        o = Odometry()
        o.header.stamp = rospy.Time(out["stamp_ns"] // 1000000000, out["stamp_ns"] % 1000000000)
        o.header.frame_id = "camera_init"
        o.child_frame_id = "body"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = out["position"]
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
         o.pose.pose.orientation.w) = out["quaternion"]
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = out["linear"]
        o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = out["angular"]
        g = Vector3Stamped()
        g.header = o.header
        g.vector.x, g.vector.y, g.vector.z = out["gravity"]
        gpub.publish(g)
        pub.publish(o)  # gravity first: the contract wants it before the first odometry
        stats["published"] += 1
        if stats["published"] % 100 == 1:
            log_stats()

    stats = {"published": 0}

    def log_stats():
        rospy.loginfo("lio_odom_adapter %s: published %d, stamps snapped %d, unmatched %d", robot,
                      stats["published"], core.snapped, core.unmatched)

    subs["imu"] = rospy.Subscriber(rospy.get_param("~imu_topic", "/%s/fastlio/imu" % robot), Imu, on_imu,
                                   queue_size=400)
    rospy.Subscriber(rospy.get_param("~points_topic", "/%s/fastlio/points" % robot), AnyMsg, on_scan, queue_size=20)
    rospy.Subscriber(rospy.get_param("~input_odometry_topic"), Odometry, on_odom, queue_size=50)
    rospy.on_shutdown(log_stats)
    rospy.spin()


if __name__ == "__main__":
    main()
