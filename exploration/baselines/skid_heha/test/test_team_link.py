#!/usr/bin/env python3
# heha_team_link.py beside the team HEHA (robot1 the server, robot2 the other HEHA robot).
# ideal: robot2's odometry and scan on its outbox reach the team HEHA's topics, HEHA's waypoint of robot2 reaches
#        robot2's delivered topic, each message once and unchanged, and heha_link_log.csv has a row with its bytes.
# relay: the node does not read the outboxes (skid_link_relay carries them); what the relay delivered to the server
#        reaches the team HEHA, and HEHA's waypoint goes to the server's outbox.
import csv
import os
import struct
import sys
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField

MODE = 'relay' if 'relay' in sys.argv[1:] else 'ideal'
N = 5


def cloud(i):
    msg = PointCloud2()
    msg.header.stamp, msg.header.frame_id = rospy.Time(100 + i), 'map'
    msg.height, msg.width = 1, 4
    msg.fields = [PointField(n, 4 * k, PointField.FLOAT32, 1) for k, n in enumerate('xyz')]
    msg.point_step, msg.row_step, msg.is_dense = 12, 48, True
    msg.data = bytes(bytearray(range(48)))
    return msg


class TeamLinkTest(unittest.TestCase):
    def test_copies(self):
        got = {}

        def recorder(key):
            return lambda m: got.setdefault(key, []).append(m)

        subs = [rospy.Subscriber('/heha/robot2/state_estimation', Odometry, recorder('odom')),
                rospy.Subscriber('/heha/robot2/registered_scan', PointCloud2, recorder('scan')),
                rospy.Subscriber('/robot2/skid/link/robot1/heha_wp_to_robot2', PointStamped, recorder('wp_delivered')),
                rospy.Subscriber('/robot1/skid/out/heha_wp_to_robot2', PointStamped, recorder('wp_outbox')),
                rospy.Subscriber('/heha/robot1/state_estimation', Odometry, recorder('server_odom'))]
        outbox = {'odom': rospy.Publisher('/robot2/skid/out/heha_odom_to_robot1', Odometry, queue_size=20),
                  'scan': rospy.Publisher('/robot2/skid/out/heha_scan_to_robot1', PointCloud2, queue_size=20)}
        delivered = {'odom': rospy.Publisher('/robot1/skid/link/robot2/heha_odom_to_robot1', Odometry, queue_size=20),
                     'scan': rospy.Publisher('/robot1/skid/link/robot2/heha_scan_to_robot1', PointCloud2,
                                             queue_size=20)}
        status = rospy.Publisher('/heha/planner/status', TwistStamped, queue_size=20)   # any message whose header is followed by numbers
        waypoint = rospy.Publisher('/heha/robot2/way_point', PointStamped, queue_size=20)
        feed = outbox if MODE == 'ideal' else delivered
        deadline = time.time() + 20
        while time.time() < deadline and not (all(p.get_num_connections() > 0 for p in feed.values())
                                              and waypoint.get_num_connections() > 0
                                              and (MODE == 'relay' or status.get_num_connections() > 0)
                                              and all(s.get_num_connections() > 0 for s in subs[:4])):
            time.sleep(0.1)
        for p in feed.values():
            self.assertGreater(p.get_num_connections(), 0, p.name)
        if MODE == 'relay':  # the outboxes belong to the relay
            for p in outbox.values():
                self.assertEqual(p.get_num_connections(), 0, p.name)
        time.sleep(1.0)   # on a loaded machine the first message sent right after the connection was lost once
        for i in range(N):
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = rospy.Time(100 + i), 'map', 'robot2/heha_sensor'
            odom.pose.pose.position.x, odom.pose.pose.orientation.w = float(i), 1.0
            feed['odom'].publish(odom)
            feed['scan'].publish(cloud(i))
            wp = PointStamped()
            wp.header.stamp, wp.header.frame_id, wp.point.y = rospy.Time(200 + i), 'map', float(i)
            waypoint.publish(wp)
            st = TwistStamped()
            st.header.frame_id = 'map'      # its first 12 bytes read as three float32: 120.0, 35.5, 0.25
            st.twist.linear.x, st.twist.linear.y = struct.unpack('<2d', struct.pack('<4f', 120.0, 35.5, 0.25, 0.0))
            status.publish(st)
            time.sleep(0.2)
        time.sleep(2.0)

        self.assertEqual([m.pose.pose.position.x for m in got.get('odom', [])], [float(i) for i in range(N)])
        self.assertEqual([m.header.stamp.secs for m in got.get('odom', [])], [100 + i for i in range(N)])
        self.assertEqual([m.child_frame_id for m in got['odom']], ['robot2/heha_sensor'] * N)
        self.assertEqual([m.header.stamp.secs for m in got.get('scan', [])], [100 + i for i in range(N)])
        self.assertEqual([bytes(m.data) for m in got['scan']], [bytes(bytearray(range(48)))] * N)
        self.assertEqual([m.point.y for m in got.get('wp_outbox', [])], [float(i) for i in range(N)])
        self.assertNotIn('server_odom', got)  # the server's own data is not this node's
        if MODE == 'relay':
            self.assertNotIn('wp_delivered', got)  # delivering is the relay's
            return
        self.assertEqual([m.point.y for m in got.get('wp_delivered', [])], [float(i) for i in range(N)])
        self.assertEqual([m.header.stamp.secs for m in got['wp_delivered']], [200 + i for i in range(N)])
        with open(os.path.join(rospy.get_param('/heha_link_log_dir'), 'heha_link_log.csv')) as f:
            rows = list(csv.DictReader(f))
        with open(os.path.join(rospy.get_param('/heha_link_log_dir'), 'heha_planner_status.csv')) as f:
            load = list(csv.DictReader(f))
        self.assertEqual([(r['perception_ms'], r['planning_ms'], r['map_age_s']) for r in load], [('120.0', '35.5', '0.250')] * N)
        self.assertEqual(sorted({(r['src'], r['dst'], r['name']) for r in rows}),
                         [('robot1', 'robot2', 'heha_wp_to_robot2'), ('robot2', 'robot1', 'heha_odom_to_robot1'),
                          ('robot2', 'robot1', 'heha_scan_to_robot1')])
        self.assertEqual(len(rows), 3 * N)
        self.assertTrue(all(int(r['bytes']) > 0 and r['delivered'] == '1' for r in rows))
        scans = [int(r['bytes']) for r in rows if r['name'] == 'heha_scan_to_robot1']
        self.assertTrue(all(b > 48 for b in scans))
        del subs


if __name__ == '__main__':
    rospy.init_node('team_link_test')
    rostest.rosrun('skid_heha', 'team_link_' + MODE, TeamLinkTest, sys.argv)
