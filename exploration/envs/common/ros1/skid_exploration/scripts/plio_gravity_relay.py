#!/usr/bin/env python3
"""Diagnosis option for Point-LIO: FAST-LIO's patched node publishes its gravity estimate per scan for the
fixed gravity-frame adapter. Point-LIO has no such output, so publish the gravity measured from the first
gated (stationary) IMU second, in the estimator's initial frame, stamped like each odometry message."""
import numpy as np, rospy
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Vector3Stamped
rospy.init_node("plio_gravity_relay")
pub = rospy.Publisher(rospy.get_param("~gravity_topic"), Vector3Stamped, queue_size=20)
acc, g = [], [None]
def on_imu(m):
    if g[0] is None:
        acc.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
        if len(acc) >= 200:
            a = np.mean(acc, axis=0); g[0] = -a / np.linalg.norm(a) * 9.81
            rospy.loginfo("plio_gravity_relay initial gravity %s", np.round(g[0], 4))
def on_odom(m):
    if g[0] is None: return
    v = Vector3Stamped(); v.header.stamp = m.header.stamp; v.header.frame_id = m.header.frame_id
    v.vector.x, v.vector.y, v.vector.z = g[0]; pub.publish(v)
rospy.Subscriber(rospy.get_param("~imu_topic"), Imu, on_imu, queue_size=400)
rospy.Subscriber(rospy.get_param("~odometry_topic"), Odometry, on_odom, queue_size=20)
rospy.spin()
