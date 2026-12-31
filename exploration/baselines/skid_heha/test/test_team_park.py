#!/usr/bin/env python3
# The team HEHA has a pose of a robot the server has never heard: its parking pose, until the first message of it arrives.
import time
import unittest

import rospy
import rostest
from nav_msgs.msg import Odometry


class Park(unittest.TestCase):
    def test_park(self):
        got = {'robot1': [], 'robot2': [], 'robot3': []}
        subs = [rospy.Subscriber('/heha/%s/state_estimation' % r, Odometry, got[r].append) for r in got]  # noqa: F841
        link = rospy.Publisher('/robot1/skid/link/robot2/heha_odom_to_robot1', Odometry, queue_size=5)
        end = time.time() + 20
        while time.time() < end and not (got['robot2'] and got['robot3'] and link.get_num_connections()):
            time.sleep(0.1)
        p = got['robot2'][0].pose.pose.position
        self.assertEqual((p.x, p.y), (-9.0, -19.0))
        self.assertAlmostEqual(p.z, -2.0 + 0.70)                      # robot2's sensor_height in campus.yaml
        self.assertAlmostEqual(got['robot3'][0].pose.pose.position.z, -1.5)   # given to its bridge by the launch file
        self.assertEqual(got['robot1'], [])                           # the server has its own
        real = Odometry()
        real.header.stamp, real.pose.pose.position.x, real.pose.pose.orientation.w = rospy.Time.now(), 7.0, 1.0
        link.publish(real)
        time.sleep(3.5)
        self.assertEqual(got['robot2'][-1].pose.pose.position.x, 7.0)
        self.assertEqual(sum(m.pose.pose.position.x == 7.0 for m in got['robot2']), 1)
        self.assertGreater(len(got['robot3']), 3)


if __name__ == '__main__':
    rospy.init_node('team_park_test')
    rostest.rosrun('skid_heha', 'team_park', Park)
