#!/usr/bin/env python3
"""Estimated LiDAR(-inertial) odometry -> the interface gt_odom_bridge publishes (SKID_LIO_BACKEND=fastlio|kissicp).

Input:  the backend's odometry of the level LiDAR/IMU reference frame (<robot>/velodyne) relative to its first pose
        (FAST-LIO: /Odometry, frame camera_init = first IMU frame; KISS-ICP: kiss_odom.py, first LiDAR frame), and the
        gated IMU stream /<robot>/fastlio/imu (fastlio_cloud_filter opens it only after 1 s of measured stillness).
Output: /<robot>/fastlio/odometry  nav_msgs/Odometry camera_init -> body, the input pose unchanged, the input stamp
        (= the scan stamp), twist in body axes from consecutive poses (the backends publish none);
        /<robot>/fastlio/gravity   gravity in camera_init from the mean of the first gravity_samples gated IMU samples
        (still by the gate), published with every odometry message.
No Gazebo state is read: start pose, gravity and time all come from the robot's own sensors.
"""
import numpy as np
import rospy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from scipy.spatial.transform import Rotation as Rot

rospy.init_node("lio_odom_adapter")
robot = rospy.get_param("~robot")
need = int(rospy.get_param("~gravity_samples", 200))
pub = rospy.Publisher(rospy.get_param("~odometry_topic", "/%s/fastlio/odometry" % robot), Odometry, queue_size=20)
gpub = rospy.Publisher(rospy.get_param("~gravity_topic", "/%s/fastlio/gravity" % robot), Vector3Stamped, queue_size=20)
acc = []
gravity = [None]
last = [None]


def on_imu(m):
    if gravity[0] is not None:
        return
    a = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
    if np.all(np.isfinite(a)):
        acc.append(a)
    if len(acc) >= need:
        mean = np.mean(acc, 0)
        gravity[0] = -mean  # specific force at rest = -gravity
        rospy.loginfo("lio_odom_adapter %s: gravity %s m/s^2 from %d still IMU samples", robot, np.round(-mean, 4), len(acc))
        imu_sub.unregister()


def on_odom(m):
    if gravity[0] is None:
        rospy.logwarn_throttle(5.0, "lio_odom_adapter %s: odometry before the IMU gravity is fixed; holding", robot)
        return
    p = m.pose.pose.position; q = m.pose.pose.orientation
    P = np.array([p.x, p.y, p.z]); Q = np.array([q.x, q.y, q.z, q.w])
    if not (np.all(np.isfinite(P)) and np.all(np.isfinite(Q)) and abs(np.linalg.norm(Q) - 1) < 0.01):
        rospy.logwarn_throttle(2.0, "lio_odom_adapter %s: non-finite odometry dropped", robot)
        return
    t = m.header.stamp.to_sec()
    R = Rot.from_quat(Q)
    v = w = np.zeros(3)
    if last[0] is not None and t > last[0][0]:
        t0, P0, R0 = last[0]; dt = t - t0
        v = R.inv().apply(P - P0) / dt
        w = (R0.inv() * R).as_rotvec() / dt
    elif last[0] is not None:
        return  # repeated or regressed stamp
    last[0] = (t, P, R)
    o = Odometry()
    o.header.stamp = m.header.stamp; o.header.frame_id = "camera_init"; o.child_frame_id = "body"
    o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = P
    o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = Q
    o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = v
    o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = w
    g = Vector3Stamped(); g.header = o.header
    g.vector.x, g.vector.y, g.vector.z = gravity[0]
    gpub.publish(g); pub.publish(o)  # gravity first: the contract wants it before the first odometry


imu_sub = rospy.Subscriber(rospy.get_param("~imu_topic", "/%s/fastlio/imu" % robot), Imu, on_imu, queue_size=400)
rospy.Subscriber(rospy.get_param("~input_odometry_topic"), Odometry, on_odom, queue_size=50)
rospy.spin()
