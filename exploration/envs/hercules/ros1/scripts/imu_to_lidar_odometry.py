#!/usr/bin/env python3
"""Odometry of the IMU -> odometry of the LiDAR, for robots whose IMU does not sit at the LiDAR.

In our Gazebo models both share one point (<robot>/velodyne), and everything after the odometry takes its pose as the LiDAR's. Here the
backends estimate the IMU's pose relative to its first pose; with parallel axes and the LiDAR at t in the IMU frame:
p_lidar = p + R t - t, the rotation and the stamp stay. ~lidar_in_imu: [x, y, z] m (forward, left, up)."""
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from hercules_bridge.frames import rotate


def move(p, q_wxyz, t):
    return np.asarray(p) + rotate(q_wxyz, t) - t


if __name__ == '__main__':
    rospy.init_node('imu_to_lidar_odometry')
    T = np.array(rospy.get_param('~lidar_in_imu'), dtype=float)
    pub = rospy.Publisher('~out', Odometry, queue_size=50)

    def on(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        p.x, p.y, p.z = move((p.x, p.y, p.z), (q.w, q.x, q.y, q.z), T)
        pub.publish(m)
    rospy.Subscriber('~in', Odometry, on, queue_size=50, tcp_nodelay=True)
    rospy.spin()
