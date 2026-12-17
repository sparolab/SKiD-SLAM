#!/usr/bin/env python3
"""Actual ROS node/worker with synthetic Campus-configured ModelStates."""
import json
import math
from pathlib import Path
import threading
import time
import unittest

import rospy
import rostest
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose, Twist
from rosgraph_msgs.msg import Clock
from hexplore_rf_sim.msg import SionnaLinkObservation, SionnaObservationStatus


class DistanceOnlyObservationTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.Lock()
        self.links = {}
        self.status = None
        self.clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        self.models = rospy.Publisher('/gazebo/model_states', ModelStates, queue_size=1)
        self.link_sub = rospy.Subscriber('/sionna_observation/links', SionnaLinkObservation,
                                         self.on_link, queue_size=200)
        self.status_sub = rospy.Subscriber('/sionna_observation/status', SionnaObservationStatus,
                                           self.on_status, queue_size=2)
        self.radios = rospy.get_param('/sionna_observation/radios')
        self.anchor = self.radios['anchor_1']['fixed_position']
        self.frequency = rospy.get_param('/sionna_observation/frequency_hz')

    def on_link(self, message):
        with self.lock:
            self.links.setdefault(message.source_stamp.to_sec(), {})[
                (message.tx_id, message.rx_id)] = message

    def on_status(self, message):
        with self.lock:
            self.status = message

    def observe(self, stamp, robot1_offset, turn=False):
        a = self.anchor
        positions = {'anchor_1': a,
                     'robot1': [a[0] + robot1_offset, a[1], a[2]],
                     'robot2': [a[0], a[1] + 10., a[2]],
                     'robot3': [a[0], a[1], a[2] + 5.]}
        states = ModelStates()
        for name, antenna in positions.items():
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = antenna
            if name != 'anchor_1':
                self.assertEqual(self.radios[name]['base_to_antenna_xyz'][:2], [0., 0.])
                pose.position.z -= self.radios[name]['base_to_antenna_xyz'][2]
            pose.orientation.w = 1.
            if name == 'robot1' and turn:
                pose.orientation.w, pose.orientation.z = 0., 1.
            states.name.append(name)
            states.pose.append(pose)
            states.twist.append(Twist())
        # Non-radio world objects must not enter the RF computation.
        wall = Pose()
        wall.position.x, wall.position.y, wall.position.z = a[0] + robot1_offset / 2., a[1], a[2]
        wall.orientation.w = 1.
        states.name.append('synthetic_nonradio_wall')
        states.pose.append(wall)
        states.twist.append(Twist())
        deadline = time.monotonic() + 15.
        while time.monotonic() < deadline:
            self.clock.publish(Clock(clock=rospy.Time.from_sec(stamp)))
            time.sleep(.03)
            self.models.publish(states)
            time.sleep(.04)
            with self.lock:
                result = dict(self.links.get(stamp, {}))
            if len(result) == 12:
                for (tx, rx), message in result.items():
                    self.assertEqual(message.status, 'VALID')
                    self.assertEqual(message.backend, 'distance_only')
                    self.assertEqual(message.scene_id, 'campus_distance_only')
                    self.assertTrue(message.config_id.endswith(':distance_only_fspl_v1'))
                    self.assertEqual(message.path_count, 1)
                    self.assertEqual(message.sionna_version, '')
                    distance = math.sqrt(sum((p - q) ** 2 for p, q in zip(positions[tx], positions[rx])))
                    expected = self.radios[tx]['tx_power_dbm'] - 20. * math.log10(
                        4. * math.pi * self.frequency * max(distance, 1.) / 299792458.)
                    self.assertAlmostEqual(message.simulated_rx_power_dbm, expected, places=8)
                    self.assertEqual(message.tx_source_type, 'fixed_anchor' if tx == 'anchor_1' else 'moving_peer')
                return result
        self.fail('No complete distance-only observation: %r' % self.status)

    def test_campus_links_use_3d_distance_without_rf_assets(self):
        first = self.observe(1., 5.)
        opposite = self.observe(2., -5., turn=True)
        farther = self.observe(3., 10.)
        key = ('anchor_1', 'robot1')
        power = first[key].simulated_rx_power_dbm
        self.assertEqual(power, first[('anchor_1', 'robot3')].simulated_rx_power_dbm)
        self.assertEqual(power, opposite[key].simulated_rx_power_dbm)
        drop = power - farther[key].simulated_rx_power_dbm
        self.assertAlmostEqual(drop, 6.020599913279624, places=8)
        result = dict(status='PASS', fixture='synthetic ModelStates; real ROS node/worker; no Gazebo',
                      scene='campus', backend='distance_only', links_per_snapshot=12, snapshots=3,
                      rf_scene_files='deliberately missing', power_5m_dbm=power,
                      power_10m_dbm=farther[key].simulated_rx_power_dbm,
                      distance_doubling_drop_db=drop, altitude_included=True,
                      equal_radius_orientation_invariant=True)
        output = Path(rospy.get_param('~output_json'))
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    rospy.init_node('distance_only_observation_test')
    rostest.rosrun('hexplore_rf_sim', 'distance_only_observation_contract', DistanceOnlyObservationTest)
