#!/usr/bin/env python3
"""Tells the stack that the robots are in the world, in place of the Gazebo spawner: the per-robot ready parameters, then the start time and
/skid_exploration/spawn_ready. The bridge opens IMU and scans only when all robots stand still, so the first IMU message of every robot is
the sign."""
import threading

import rospy
from sensor_msgs.msg import Imu

if __name__ == '__main__':
    rospy.init_node('start_signal')
    robots = rospy.get_param('~robots').split(',')
    rospy.set_param('/skid_exploration/spawn_ready', False)
    seen = {r: threading.Event() for r in robots}
    subs = [rospy.Subscriber('/%s/imu/data' % r, Imu, lambda _m, r=r: seen[r].set(), queue_size=1) for r in robots]
    while not rospy.is_shutdown() and not all(e.wait(0.2) for e in seen.values()):
        pass
    if not rospy.is_shutdown():
        for s in subs:
            s.unregister()
        for r in robots:
            rospy.set_param('/sequential_scout_spawner/%s_ready' % r, True)
        rospy.set_param('/skid_exploration/start_s', rospy.get_time())
        rospy.set_param('/skid_exploration/spawn_ready', True)
        rospy.loginfo('start_signal: %s ready at %.2f s', ', '.join(robots), rospy.get_time())
        rospy.spin()
