#!/usr/bin/env python3
"""Stand-in for two robots' inputs, each in its own frame: standing still on flat ground inside a 30 m square of walls
with a gap. ~robots: {name: [LiDAR above the model origin, LiDAR above the ground]}: the odometry starts with the
first, as this stack's does, and the ground lies the second below the LiDAR. For pair.test (no simulator)."""
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField


def cloud(points, frame, stamp):
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = 1, len(points)
    m.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    m.point_step, m.row_step, m.is_dense = 16, 16 * len(points), True
    m.data = np.asarray(points, np.float32).tobytes()
    return m


def main():
    rospy.init_node('pair_inputs')
    g = np.mgrid[-15:15.01:0.4, -15:15.01:0.4].reshape(2, -1).T
    w, h = np.linspace(-15, 15, 76), np.linspace(0.05, 2.75, 10)      # heights above the ground
    edge = [(a, -15.0) for a in w] + [(a, 15.0) for a in w] + [(-15.0, a) for a in w if abs(a) > 3] + [(15.0, a) for a in w]
    pubs = {}
    for robot, (above_origin, above_ground) in rospy.get_param('~robots').items():
        floor = above_origin - above_ground                           # own z of the ground
        ground = np.c_[g, np.full(len(g), floor), np.zeros(len(g))]
        walls = np.array([(x, y, floor + z, 0.0) for z in h for x, y in edge])
        low = walls[walls[:, 2] < floor + 1.35].copy()
        low[:, 3] = low[:, 2] - floor                                 # terrain maps: intensity = height above the ground
        scan, terrain = np.r_[ground[::3], walls], np.r_[ground, low]
        n = '/%s/' % robot
        pubs[robot] = (above_origin, rospy.Publisher(n + 'state_estimation_at_scan', Odometry, queue_size=5),
                       [(rospy.Publisher(n + 'registered_scan_tare', PointCloud2, queue_size=2), scan),
                        (rospy.Publisher(n + 'terrain_map', PointCloud2, queue_size=2), terrain),
                        (rospy.Publisher(n + 'terrain_map_ext', PointCloud2, queue_size=2), terrain)])
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        stamp = rospy.Time.now()
        for robot, (z, odometry, clouds) in pubs.items():
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.pose.pose.orientation.w = stamp, robot + '/map', 1.0
            o.pose.pose.position.z = z
            odometry.publish(o)
            for pub, points in clouds:
                pub.publish(cloud(points, o.header.frame_id, stamp))
        rate.sleep()


if __name__ == '__main__':
    main()
