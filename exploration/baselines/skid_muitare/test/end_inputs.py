#!/usr/bin/env python3
"""Stand-in for the inputs of several robots with nothing to explore, and the clock: each robot stands still on flat
ground in a closed room (walls on all four sides, ~half_m from the robot), in its own frame. The node publishes
/clock itself, ~speed times faster than the wall clock, so that a test can pass 300 s of a planner's time in a few
tens of seconds. For end_rule.test (no simulator)."""
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField


def cloud(points, frame, stamp):
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = 1, len(points)
    m.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    m.point_step, m.row_step, m.is_dense = 16, 16 * len(points), True
    m.data = np.asarray(points, np.float32).tobytes()
    return m


def room(half, floor):
    """(scan, terrain map) of the closed room: the ground and four walls 2.75 m high."""
    g = np.mgrid[-half:half + 0.01:0.4, -half:half + 0.01:0.4].reshape(2, -1).T
    w, h = np.arange(-half, half + 0.01, 0.4), np.linspace(0.05, 2.75, 10)
    edge = [(a, -half) for a in w] + [(a, half) for a in w] + [(-half, a) for a in w] + [(half, a) for a in w]
    ground = np.c_[g, np.full(len(g), floor), np.zeros(len(g))]
    walls = np.array([(x, y, floor + a, 0.0) for a in h for x, y in edge])
    low = walls[walls[:, 2] < floor + 1.35].copy()
    low[:, 3] = low[:, 2] - floor                                     # terrain maps: intensity = height above the ground
    return np.r_[ground, walls], np.r_[ground, low]


def main():
    rospy.init_node('end_inputs')
    robots = rospy.get_param('~robots').split(',')
    z, speed = float(rospy.get_param('~above_origin')), float(rospy.get_param('~speed'))
    scan, terrain = room(float(rospy.get_param('~half_m')), z - float(rospy.get_param('~above_ground')))
    clock = rospy.Publisher('/clock', Clock, queue_size=10)
    pubs = [(r + '/map', rospy.Publisher('/%s/state_estimation_at_scan' % r, Odometry, queue_size=5),
             [(rospy.Publisher('/%s/registered_scan_tare' % r, PointCloud2, queue_size=2), scan),
              (rospy.Publisher('/%s/terrain_map' % r, PointCloud2, queue_size=2), terrain),
              (rospy.Publisher('/%s/terrain_map_ext' % r, PointCloud2, queue_size=2), terrain)]) for r in robots]
    t, step, sent = 1.0, 0.01 * speed, 0.0            # the clock: 100 messages a wall second; inputs every 0.2 s of it
    while not rospy.is_shutdown():
        stamp = rospy.Time.from_sec(t)
        clock.publish(Clock(clock=stamp))
        if t - sent >= 0.2:
            sent = t
            for frame, odometry, clouds in pubs:
                o = Odometry()
                o.header.stamp, o.header.frame_id, o.pose.pose.orientation.w = stamp, frame, 1.0
                o.pose.pose.position.z = z
                odometry.publish(o)
                for pub, points in clouds:
                    pub.publish(cloud(points, frame, stamp))
        t += step
        time.sleep(0.01)


if __name__ == '__main__':
    main()
