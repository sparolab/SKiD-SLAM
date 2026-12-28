#!/usr/bin/env python3
"""The ROS 1 node of the BIEVR-LIO relay (SKID_R2_LIO_BACKEND=bievr). What it does, its topics, the start check and the
class it runs (BievrRelay) are in the package's module skid_exploration.bievr_odom_relay
(src/skid_exploration/bievr_odom_relay.py), which the ROS 2 node uses too; here are the parameters, the
subscriptions and the publishers."""
import sys
import threading

from skid_exploration.bievr_odom_relay import NS, BievrRelay, describe, timed_cloud


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2, PointField

    rospy.init_node("bievr_odom_relay")
    robot = rospy.get_param("~robot")
    core = BievrRelay(rospy.get_param("~window_s", 0.2), rospy.get_param("~standstill_gyro_std", 0.05),
                      rospy.get_param("~standstill_acc_std", 1.5), rospy.get_param("~standstill_acc_norm_tol", 0.3),
                      rospy.get_param("~gravity", 9.8), rospy.get_param("~max_gravity_mismatch_deg", 1.0),
                      init_timeout_s=rospy.get_param("~init_timeout_s", 5.0),
                      stamp_snap_s=rospy.get_param("~stamp_snap_s", 1e-3))
    gap_scans = int(rospy.get_param("~pose_gap_scans", 20))
    pub = rospy.Publisher(rospy.get_param("~output_topic", "/%s/lio_core/odometry" % robot), Odometry, queue_size=50)
    cloud_pub = rospy.Publisher(rospy.get_param("~timed_points_topic", "/%s/lio_core/points_timed" % robot),
                                PointCloud2, queue_size=50)
    state = {"reported": False, "exit": 0}
    subs = {}
    lock = threading.Lock()   # the subscribers call back on their own threads

    def fail(event, text):
        rospy.logfatal("bievr_odom_relay %s: EVENT %s %s; ending the run.", robot, event, text)
        sys.stdout.flush()
        sys.stderr.flush()
        state["exit"] = 3
        rospy.signal_shutdown(event)

    def publish(poses):
        if core.state != "waiting" and not state["reported"]:
            state["reported"] = True
            subs["imu"].unregister()
            if core.state == "ok":
                rospy.loginfo("bievr_odom_relay %s: EVENT bievr_init_ok at %s", robot, describe(core.check))
                sys.stdout.flush()   # a piped stdout is block-buffered: the line would reach launch.log only at exit
            elif core.check["reason"] == "no_pose":
                fail("bievr_init_timeout", "(%s)" % describe(core.check))
                return
            else:
                fail("bievr_init_not_standstill", "(%s) at %s. BIEVR-LIO takes its biases and start attitude from "
                     "this window" % (core.check["reason"], describe(core.check)))
                return
        for t, P, Q in poses:
            o = Odometry()
            o.header.stamp = rospy.Time(t // NS, t % NS)
            o.header.frame_id = "camera_init"
            o.child_frame_id = "body"
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = P
            (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
             o.pose.pose.orientation.w) = Q
            pub.publish(o)

    def on_cloud(m):
        timed = timed_cloud([(f.name, f.offset, f.datatype, f.count) for f in m.fields], m.point_step, m.data)
        if timed is not None:
            fields, step, data = timed
            m.fields = [PointField(*f) for f in fields]
            m.point_step, m.row_step, m.data = step, step * m.width, data
        with lock:
            alive = core.add_scan(m.header.stamp.to_nsec())
            if not alive:
                publish([])
                return
            waiting = core.scans_waiting()
        cloud_pub.publish(m)
        if waiting >= gap_scans:
            rospy.logwarn_throttle(10.0, "bievr_odom_relay %s: EVENT bievr_pose_gap %d gated scans without a pose "
                                   "(counts %s)" % (robot, waiting, core.counts))

    def on_imu(m):
        g, a = m.angular_velocity, m.linear_acceleration
        with lock:
            publish(core.add_imu(m.header.stamp.to_nsec(), (g.x, g.y, g.z), (a.x, a.y, a.z)))

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        with lock:
            publish(core.add_pose(m.header.stamp.to_nsec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))

    subs["imu"] = rospy.Subscriber(rospy.get_param("~imu_topic", "/%s/fastlio/imu" % robot), Imu, on_imu,
                                   queue_size=2000)
    rospy.Subscriber(rospy.get_param("~input_topic", "/%s/lio_core/bievr_lio/odom" % robot), Odometry, on_odom,
                     queue_size=100)
    rospy.Subscriber(rospy.get_param("~points_topic", "/%s/fastlio/points" % robot), PointCloud2, on_cloud,
                     queue_size=50, buff_size=1 << 26)
    rospy.on_shutdown(lambda: rospy.loginfo("bievr_odom_relay %s: %s", robot, core.counts))
    rospy.spin()
    sys.exit(state["exit"])


if __name__ == "__main__":
    main()
