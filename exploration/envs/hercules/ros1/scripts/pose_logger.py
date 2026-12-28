#!/usr/bin/env python3
"""Writes each robot's own pose (state_estimation, 10 Hz, with its stamp) to <log_dir>/state_<robot>.csv. checks/tilt_report.py compares it
afterwards with the simulator's stamped truth file. This node does not read ground truth."""
import rospy
from nav_msgs.msg import Odometry

if __name__ == '__main__':
    rospy.init_node('pose_logger')
    folder, files = rospy.get_param('~log_dir'), {}

    def on(m, r):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        files[r].write('%d,%.5f,%.5f,%.5f,%.8f,%.8f,%.8f,%.8f\n' % (m.header.stamp.to_nsec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    for r in rospy.get_param('~robots').split(','):
        files[r] = open('%s/state_%s.csv' % (folder, r), 'w', buffering=1)
        files[r].write('stamp_ns,x,y,z,qx,qy,qz,qw\n')
        rospy.Subscriber('/%s/state_estimation' % r, Odometry, on, callback_args=r, queue_size=50)
    rospy.spin()
