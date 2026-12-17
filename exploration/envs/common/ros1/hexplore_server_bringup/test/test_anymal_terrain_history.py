#!/usr/bin/env python3
"""Exercise the existing AEDE analyzer with real point-cloud semantics."""
import math
import threading
import time
import unittest

import rospy
import rostest
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


class AnymalTerrainHistory(unittest.TestCase):
    def setUp(self):
        self.lock = threading.Lock()
        self.latest = None
        self.odom = rospy.Publisher('/terrain_history_test/odom', Odometry, queue_size=5)
        self.scan = rospy.Publisher('/terrain_history_test/scan', PointCloud2, queue_size=5)
        self.sub = rospy.Subscriber('/terrain_history_test/map', PointCloud2, self.map, queue_size=5)
        self.fields = [PointField(name, 4*i, PointField.FLOAT32, 1)
                       for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and (not self.odom.get_num_connections() or
                                                not self.scan.get_num_connections()):
            time.sleep(.05)
        self.assertTrue(self.odom.get_num_connections() and self.scan.get_num_connections())
        self.assertTrue(rospy.get_param('/terrain_history_test/terrainAnalysis/clearDyObs'))

    def map(self, msg):
        with self.lock:
            self.latest = msg

    def publish(self, points, sensor_x, stamp):
        odom = Odometry()
        odom.header = Header(stamp=stamp, frame_id='map')
        odom.pose.pose.position.x = sensor_x
        odom.pose.pose.position.z = .88
        odom.pose.pose.orientation.w = 1
        self.odom.publish(odom)
        time.sleep(.08)  # the producer uses the most recent odometry callback
        self.scan.publish(point_cloud2.create_cloud(odom.header, self.fields, points))
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            with self.lock:
                msg = self.latest
            # AEDE converts the incoming stamp through a floating-point
            # seconds value, which can round nanoseconds at wall-clock epochs.
            if msg is not None and abs((msg.header.stamp - stamp).to_sec()) < 1e-5:
                return list(point_cloud2.read_points(msg, field_names=('x','y','z','intensity'), skip_nans=True))
            time.sleep(.03)
        self.fail('terrain analyzer did not publish the input scan')

    def test_observed_floor_expiry_and_current_hazards(self):
        now = rospy.Time.now()
        floor = [(x*.05, y*.05, 0., 0.) for x in range(-20, 21) for y in range(-20, 21)]
        # First observe the patch while it is outside the sensor blind region.
        for i in range(3):
            self.publish(floor, -1., now + rospy.Duration(i*.1))
        outside = [p for p in floor if math.hypot(p[0],p[1]) > .5]
        retained = self.publish(outside, 0., now + rospy.Duration(.4))
        measured = [p for p in retained if .10 < math.hypot(p[0],p[1]) < .25 and
                    abs(p[2]) < .01 and p[3] <= .1]
        self.assertGreater(len(measured), 3, 'observed floor disappeared near the sensor')

        obstacle = [(x*.02+.40, y*.02, .25, 0.) for x in range(-3,4) for y in range(-3,4)]
        close_obstacle = [(x*.01+.08, y*.01, .25, 0.) for x in range(-3,4) for y in range(-3,4)]
        blocked = self.publish(outside + obstacle + close_obstacle, 0., now + rospy.Duration(.5))
        self.assertTrue(any(math.hypot(p[0]-.40,p[1]) < .14 and p[3] > .1 for p in blocked),
                        'new obstacle was not classified above the observed floor')
        self.assertTrue(any(math.hypot(p[0]-.08,p[1]) < .05 and p[3] > .1 for p in blocked),
                        'the near-sensor voxel hid a newly observed obstacle')

        drop = [(x*.02-.40, y*.02, -.25, 0.) for x in range(-3,4) for y in range(-3,4)]
        stepped = self.publish(outside + drop, 0., now + rospy.Duration(.6))
        self.assertTrue(any(math.hypot(p[0]+.40,p[1]) < .16 and p[3] > .1 for p in stepped),
                        'a newly observed drop failed to mark the older surface as a hazard')

        # History is bounded: when this patch has not been seen for the
        # configured lifetime it must not be fabricated as fresh ground.
        decay = rospy.get_param('/terrain_history_test/terrainAnalysis/decayTime')
        far = [(1.5+x*.05, y*.05, 0., 0.) for x in range(10) for y in range(-10,11)]
        expired = self.publish(far, 0., now + rospy.Duration(decay+3.))
        self.assertFalse(any(math.hypot(p[0],p[1]) < .25 and p[3] <= .1 for p in expired),
                         'unobserved ground survived beyond its configured lifetime')


if __name__ == '__main__':
    rospy.init_node('anymal_terrain_history_test')
    rostest.rosrun('hexplore_server_bringup', 'anymal_terrain_history', AnymalTerrainHistory)
