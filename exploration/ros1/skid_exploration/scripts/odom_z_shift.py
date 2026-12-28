#!/usr/bin/env python3
"""Republish an Odometry with its position z shifted by ~dz_m.

Kinematic drone only: TARE places viewpoints at terrain height + 0.75 m and links a
robot to them only within a small height difference, so it is fed the drone's pose
lowered to where a Scout's LiDAR would be. Odometry, merging and mapping keep the
real pose."""
import rospy
from nav_msgs.msg import Odometry

rospy.init_node("odom_z_shift")
dz = float(rospy.get_param("~dz_m"))
pub = rospy.Publisher(rospy.get_param("~output_topic"), Odometry, queue_size=20)


def on_odom(m):
    m.pose.pose.position.z += dz
    pub.publish(m)


rospy.Subscriber(rospy.get_param("~input_topic"), Odometry, on_odom, queue_size=20)
rospy.spin()
