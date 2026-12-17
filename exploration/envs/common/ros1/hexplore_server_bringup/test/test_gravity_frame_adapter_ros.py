#!/usr/bin/env python3
"""Synthetic message integration only: no Gazebo, GT, robot command or inference."""
import json
import math
import struct
import subprocess
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String


class GravityAdapterContract(unittest.TestCase):
    def setUp(self):
        self.status = {}; self.outputs = {r: {'odom': [], 'cloud': []} for r in ('good', 'bad')}
        self.json_errors = []
        self.publishers = {}
        self.subscribers = []
        for robot in ('good', 'bad'):
            prefix = '/gravity_fixture_' + robot
            self.publishers[robot] = [rospy.Publisher(prefix + '/fastlio/' + topic, cls, queue_size=10)
                                      for topic, cls in [('gravity', Vector3Stamped), ('odometry', Odometry), ('cloud_registered', PointCloud2)]]
            self.subscribers.append(rospy.Subscriber(prefix + '/fastlio_gravity_adapter/status', String,
                                                    lambda message, r=robot: self.on_status(r, message)))
            for topic, cls, key in [('odometry', Odometry, 'odom'), ('cloud_registered', PointCloud2, 'cloud')]:
                self.subscribers.append(rospy.Subscriber(prefix + '/fastlio/gravity_aligned/' + topic, cls,
                                                        lambda message, r=robot, k=key: self.outputs[r][k].append(message)))
        self.wait(lambda: all(p.get_num_connections() for row in self.publishers.values() for p in row))

    def on_status(self, robot, message):
        try:
            def bad_number(value): raise ValueError(value)
            self.status[robot] = json.loads(message.data, parse_constant=bad_number)
        except ValueError as error: self.json_errors.append(str(error))

    def wait(self, condition, timeout=5):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not condition() and not rospy.is_shutdown(): time.sleep(.01)
        self.assertTrue(condition(), 'condition timed out')

    @staticmethod
    def triple(stamp, g=(0, -1, -1)):
        header = Header(stamp=stamp, frame_id='camera_init')
        gravity = Vector3Stamped(header=header); gravity.vector.x, gravity.vector.y, gravity.vector.z = g
        odom = Odometry(header=header, child_frame_id='body'); odom.pose.pose.orientation.w = 1
        odom.pose.pose.position.x = 1; odom.pose.pose.position.y = 2; odom.pose.pose.position.z = 3
        odom.twist.twist.linear.x = 4
        cloud = PointCloud2(header=header, height=1, width=1, is_dense=True, point_step=16, row_step=16)
        cloud.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud.data = struct.pack('<ffff', 1, 2, 3, 42)
        return gravity, odom, cloud

    def test_actual_ros_message_boundary(self):
        # A stale complete triple is never published or used to fix the frame.
        stale = self.triple(rospy.Time.now() - rospy.Duration(2))
        for publisher, message in zip(self.publishers['good'], stale): publisher.publish(message)
        time.sleep(.1); self.assertEqual(self.outputs['good']['odom'], [])
        current = self.triple(rospy.Time.now())
        self.publishers['good'][1].publish(current[1]); self.publishers['good'][2].publish(current[2])
        time.sleep(.1); self.assertEqual(self.outputs['good']['odom'], [])
        # Gravity can arrive last; no receipt-time pose substitution is performed.
        self.publishers['good'][0].publish(current[0])
        self.wait(lambda: len(self.outputs['good']['odom']) == len(self.outputs['good']['cloud']) == 1)
        self.wait(lambda: self.status.get('good', {}).get('published_triples') == 1)
        original_rotation = self.status['good']['rotation_xyzw']
        self.assertEqual(rospy.get_param('/gravity_fixture_good/fastlio_gravity_adapter/latched_frame_guard'), 'synthetic_good_session')
        odom = self.outputs['good']['odom'][0]; cloud = self.outputs['good']['cloud'][0]
        self.assertEqual(odom.header.stamp, current[0].header.stamp)
        self.assertEqual(cloud.header.stamp, odom.header.stamp)
        self.assertEqual(odom.header.frame_id, 'gravity_fixture_good/fastlio_gravity_aligned')
        self.assertEqual(odom.child_frame_id, 'body'); self.assertEqual(odom.twist.twist.linear.x, 4)
        x, y, z, intensity = struct.unpack('<ffff', cloud.data)
        for actual, expected in zip((x, y, z), (odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z)):
            self.assertAlmostEqual(actual, expected, places=5)
        self.assertEqual(intensity, 42)
        # Later gravity changes do not silently alter the published map frame.
        second = self.triple(rospy.Time.now(), (2, 1, -8))
        for i in (2, 0, 1): self.publishers['good'][i].publish(second[i])
        self.wait(lambda: len(self.outputs['good']['odom']) == 2)
        self.wait(lambda: self.status.get('good', {}).get('published_triples') == 2)
        self.assertEqual(self.status['good']['rotation_xyzw'], original_rotation)
        self.assertEqual(self.outputs['good']['cloud'][1].data, cloud.data)
        # No new input becomes stale WAITING; a source-session regression is terminal.
        self.wait(lambda: self.status.get('good', {}).get('status') == 'WAITING')
        regressed = self.triple(current[0].header.stamp - rospy.Duration(.01))
        self.publishers['good'][0].publish(regressed[0])
        self.wait(lambda: self.status.get('good', {}).get('status') == 'FAILED')
        self.assertEqual(self.outputs['good']['odom'].__len__(), 2)
        # NaN gravity alone must fail closed while status remains parseable JSON.
        invalid = self.triple(rospy.Time.now(), (math.nan, 0, -9.8))
        self.publishers['bad'][0].publish(invalid[0])
        self.wait(lambda: self.status.get('bad', {}).get('status') == 'FAILED')
        self.assertEqual(self.status['bad']['current_gravity_xyz'], [0, 0, 0])
        self.assertEqual(self.outputs['bad']['odom'], []); self.assertEqual(self.json_errors, [])
        # A prior used frame guard survives a process lifecycle. A new process
        # in the same ROS session refuses to initialize another rotation.
        rospy.set_param('/gravity_fixture_restart/fastlio_gravity_adapter/latched_frame_guard', 'prior_session')
        rejected = subprocess.run(['rosrun', 'hexplore_server_bringup', 'fastlio_gravity_adapter',
                                   '__name:=fastlio_gravity_adapter', '__ns:=/gravity_fixture_restart',
                                   '_robot_id:=gravity_fixture_restart'], capture_output=True, text=True, timeout=5)
        self.assertEqual(rejected.returncode, 1)
        self.assertEqual(rospy.get_param('/gravity_fixture_restart/fastlio_gravity_adapter/latched_frame_guard'), 'prior_session')


if __name__ == '__main__':
    rospy.init_node('gravity_frame_adapter_contract', anonymous=True)
    rostest.rosrun('hexplore_server_bringup', 'gravity_frame_adapter_contract', GravityAdapterContract)
