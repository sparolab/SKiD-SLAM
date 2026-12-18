#!/usr/bin/env python3
"""Write nav_msgs/Odometry (header stamp, pose) as TUM lines. usage: odom_to_tum.py TOPIC OUT"""
import sys
import rospy
from nav_msgs.msg import Odometry

topic, out = sys.argv[1:3]
f = open(out, "w")


def cb(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    f.write("%.6f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n" % (m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    f.flush()


rospy.init_node("odom_to_tum", anonymous=True)
rospy.Subscriber(topic, Odometry, cb, queue_size=10000)
rospy.spin()
