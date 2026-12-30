#!/usr/bin/env python3
"""The ROS 1 node of the odometry adapter (SKID_LIO_BACKEND=fastlio|kissicp|kissimu). What it does, its topics and the
classes it runs (OdomAdapter, Relevel, ForceLog, TiltLine) are in the package's module skid_exploration.lio_odom_adapter
(src/skid_exploration/lio_odom_adapter.py), which the ROS 2 node uses too; here are the parameters, the
subscriptions and the publishers."""
import json
import struct
import threading
import time

import numpy as np

from skid_exploration.lio_odom_adapter import ForceLog, OdomAdapter, TiltLine


def main():
    import rospy
    from rospy.msg import AnyMsg
    from geometry_msgs.msg import Vector3Stamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    rospy.init_node("lio_odom_adapter")
    robot = rospy.get_param("~robot")
    # ~relevel_tau_s (s; 0 = off, the default): Relevel's averaging time. ~relevel_status_log: a JSON line every 10 s.
    tau = float(rospy.get_param("~relevel_tau_s", 0.0))
    core = OdomAdapter(rospy.get_param("~gravity_samples", 200), rospy.get_param("~stamp_snap_s", 1e-3),
                       relevel_tau_s=tau)
    lock = threading.Lock()    # rospy calls each subscriber from its own thread
    status_path = rospy.get_param("~relevel_status_log", "") if tau else ""
    status = {"file": open(status_path, "a") if status_path else None, "next_ns": None, "wall_s": 0.0}
    force_path = rospy.get_param("~force_log", "")
    force, force_file = (ForceLog(), open(force_path, "a", 1)) if force_path else (None, None)
    tilt = TiltLine() if force_path else None    # log only, from the force log's own numbers
    pub = rospy.Publisher(rospy.get_param("~odometry_topic", "/%s/fastlio/odometry" % robot), Odometry, queue_size=20)
    gpub = rospy.Publisher(rospy.get_param("~gravity_topic", "/%s/fastlio/gravity" % robot), Vector3Stamped,
                           queue_size=20)
    subs = {}

    def on_imu(m):
        a = m.linear_acceleration
        with lock:
            fixed = core.add_imu((a.x, a.y, a.z), m.header.stamp.to_nsec())
            if force is not None:
                force.add((a.x, a.y, a.z))
        if fixed:
            rospy.loginfo("lio_odom_adapter %s: gravity %s m/s^2 from %d still IMU samples", robot,
                          np.round(core.gravity, 4), len(core.acc))
            if core.relevel is None:
                if force is None:
                    subs["imu"].unregister()
            else:   # the re-level keeps reading the gated IMU (linear_acceleration only; the orientation field is never read)
                rospy.loginfo("lio_odom_adapter %s: re-level on, tau %.1f s", robot, tau)

    def log_relevel(stamp_ns, wall_s):
        status["wall_s"] += wall_s
        if status["file"] is None or (status["next_ns"] is not None and stamp_ns < status["next_ns"]):
            return
        status["next_ns"] = stamp_ns + 10 * 1000000000
        row = dict(t=stamp_ns * 1e-9, robot=robot, **core.relevel.status())
        row["ms_per_pose"] = 1e3 * status["wall_s"] / max(core.relevel.poses, 1)
        status["file"].write(json.dumps(row) + "\n")
        status["file"].flush()

    def on_scan(m):
        # header only: seq, stamp.secs, stamp.nsecs are the first 12 bytes of a serialized PointCloud2
        _, secs, nsecs = struct.unpack_from("<III", m._buff, 0)
        core.add_scan_stamp(secs * 1000000000 + nsecs)

    def on_odom(m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        with lock:
            started = time.perf_counter()
            out = core.add_pose(m.header.stamp.to_nsec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
            if out is not None and core.relevel is not None:
                log_relevel(out["stamp_ns"], time.perf_counter() - started)
            if out is not None and force is not None:
                force_file.write(force.line(out["stamp_ns"], out["quaternion"]))
                force_mean, force_n = force.mean, force.used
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
        if tilt is not None:   # after the pose is out: a line in the log, nothing else
            said = tilt.add(out["stamp_ns"], force_mean, force_n, out["quaternion"], out["gravity"])
            if said is not None:
                rospy.logwarn("lio_odom_adapter %s: EVENT odometry_tilt_%s t=%.1f, attitude and measured gravity %.1f deg apart "
                              "(mean over %.0f s, limit %.0f)", robot, said[0], out["stamp_ns"] * 1e-9, said[1],
                              tilt.WINDOW_S, tilt.LIMIT_DEG)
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
