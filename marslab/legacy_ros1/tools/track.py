#!/usr/bin/env python3
"""Log the rover track (/gt_odom, every 0.2 m) to /ws/marslab/runs/track.json for snapshots."""
import json, rospy
from nav_msgs.msg import Odometry
rospy.init_node('track'); h = []
def cb(o):
    p = o.pose.pose.position
    if not h or (p.x - h[-1][0]) ** 2 + (p.y - h[-1][1]) ** 2 > 0.04: h.append([p.x, p.y, p.z, o.header.stamp.to_sec()])
rospy.Subscriber('/gt_odom', Odometry, cb)
while not rospy.is_shutdown():
    rospy.sleep(2.0); json.dump(h, open('/ws/marslab/runs/track.json', 'w'))
