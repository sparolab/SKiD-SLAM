"""rssi_planner_inlet_node on synthetic inputs, one robot in the fleet mode, wall time, no simulator.

ROS 2 counterpart of the first part of the ROS 1 offline test rssi_planner_inlet_offline.py (which needs a ROS 1
master and is not ported). The test feeds the node what rssi_gradient_exploration publishes (the viewpoint cue and
arrival samples) and an odometry, and checks:
  1. the accepted cue is forwarded to the planner: /robot1/gbplanner/rssi_cue (Vector3Stamped) = direction x signal
     confidence, z = progress_reference_m, stamped with the RF measurement; /robot1/rssi_guidance_active true;
  2. TARE's arrival judge: three samples above rf_arrival_hold_dbm (touch phase off) -> /robot1/rf_arrival_hold true,
     and the transition in <log_dir>/robot1_rssi_inlet.jsonl;
  3. the end of the pre-merge phase (/robot1/gradient_only_premerge_active false) withdraws the cue (zero vector) and
     releases the hold.
"""
import json
import math
import os
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

LOG_DIR = tempfile.mkdtemp(prefix='skid_rendezvous_inlet_test_')
ROBOT = 'robot1'
FRAME = ROBOT + '/map'


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='skid_rendezvous', executable='rssi_planner_inlet_node', name='rssi_planner_inlet',
        namespace=ROBOT, output='screen', parameters=[{
            'robot': ROBOT, 'frame_id': FRAME, 'rssi_source_mode': 'fixed_anchor', 'rssi_source_id': 'anchor_1',
            # rf_arrival_touch_dbm left out: empty, the touch phase is off
            'independent_rssi': False, 'rf_arrival_hold_dbm': '-50', 'log_dir': LOG_DIR}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {'inlet': node}


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class PlannerInletTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_rssi_planner_inlet')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds_):
        end = time.time() + seconds_
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def now(self):
        return seconds(self.node.get_clock().now().to_msg())

    def test_cue_hold_and_premerge_end(self):
        node = self.node
        cues, holds, active = [], [], []
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subs = [
            node.create_subscription(Vector3Stamped, '/%s/gbplanner/rssi_cue' % ROBOT, cues.append, latched),
            node.create_subscription(Bool, '/%s/rf_arrival_hold' % ROBOT, lambda m: holds.append(m.data), latched),
            node.create_subscription(Bool, '/%s/rssi_guidance_active' % ROBOT, lambda m: active.append(m.data),
                                     latched)]
        cue_pub = node.create_publisher(String, '/%s/rssi_viewpoint_cue' % ROBOT,  # latched, as the gradient node's
                                        QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        sample_pub = node.create_publisher(String, '/%s/rf_arrival_sample' % ROBOT, 64)
        odom_pub = node.create_publisher(Odometry, '/%s/state_estimation' % ROBOT, 5)
        premerge_pub = node.create_publisher(Bool, '/%s/gradient_only_premerge_active' % ROBOT,
                                             QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.time() + 20
        while time.time() < deadline and not all(
                p.get_subscription_count() > 0 for p in (cue_pub, sample_pub, odom_pub, premerge_pub)):
            self.spin_for(0.1)
        for p in (cue_pub, sample_pub, odom_pub, premerge_pub):
            self.assertGreater(p.get_subscription_count(), 0, 'the inlet does not subscribe ' + p.topic_name)

        origin = self.now() - 5.0

        def feed(level, steps, until):
            for _ in range(steps):
                t = self.now()
                odom = Odometry()
                odom.header.frame_id = FRAME
                odom.header.stamp = node.get_clock().now().to_msg()
                odom.pose.pose.position.x = 1.0
                odom.pose.pose.orientation.w = 1.0
                odom_pub.publish(odom)
                cue = {'schema': 'rssi_viewpoint_cue_v1', 'frame_id': FRAME, 'origin_epoch': 1,
                       'origin_source_stamp_s': origin, 'stamp_s': t, 'usable': True,
                       'rf_source_mode': 'fixed_anchor', 'rf_source_id': 'anchor_1',
                       'source_stamp_s': t - 0.2, 'own_pose_source_stamp_s': t - 0.05,
                       'vector_xy': [2.0, 0.0], 'signal_confidence': 0.8, 'progress_reference_m': 2.0}
                cue_pub.publish(String(data=json.dumps(cue)))
                sample = {'schema': 'rf_arrival_sample_v1', 'frame_id': FRAME, 'origin_epoch': 1,
                          'origin_source_stamp_s': origin, 'source_stamp_s': t, 'rssi_dbm': level,
                          'rf_source_mode': 'fixed_anchor', 'rf_source_id': 'anchor_1'}
                sample_pub.publish(String(data=json.dumps(sample)))
                self.spin_for(0.2)
                if until():
                    return True
            return until()

        # 1. a weak level: the cue is forwarded, no hold
        forwarded = lambda: any(abs(c.vector.x) > 0 for c in cues) and bool(active) and active[-1]  # noqa: E731
        self.assertTrue(feed(-70.0, 50, forwarded), 'no usable cue forwarded: %s' % [c.vector for c in cues[-3:]])
        cue = [c for c in cues if abs(c.vector.x) > 0][-1]
        self.assertEqual(cue.header.frame_id, FRAME)
        self.assertAlmostEqual(cue.vector.x, 0.8, places=6)   # unit direction x signal_confidence
        self.assertAlmostEqual(cue.vector.y, 0.0, places=6)
        self.assertAlmostEqual(cue.vector.z, 2.0, places=6)   # progress_reference_m
        self.assertLess(seconds(cue.header.stamp), self.now())  # the RF measurement's stamp
        self.assertFalse(any(holds), 'held at -70 dBm with hold level -50 dBm')

        # 2. above the hold level: the judge holds the robot
        self.assertTrue(feed(-40.0, 40, lambda: bool(holds) and holds[-1]), 'no rf_arrival_hold: %s' % holds)
        with open(os.path.join(LOG_DIR, ROBOT + '_rssi_inlet.jsonl')) as log:
            log_events = [json.loads(line) for line in log if line.strip()]
        self.assertEqual(log_events[0]['event'], 'started')
        self.assertTrue(any(e['event'] == 'rf_arrival_transition' and 'hold ON' in e['transition']
                            for e in log_events), 'no hold transition in the log')

        # 3. the pre-merge phase ends: cue withdrawn, hold released
        premerge_pub.publish(Bool(data=False))
        withdrawn = lambda: (bool(holds) and not holds[-1] and bool(cues) and  # noqa: E731
                             math.hypot(cues[-1].vector.x, cues[-1].vector.y) == 0.0)
        self.assertTrue(feed(-40.0, 40, withdrawn),
                        'cue or hold not released after the pre-merge phase: hold %s, cue %s'
                        % (holds[-3:], cues[-1].vector if cues else None))
        del subs


@launch_testing.post_shutdown_test()
class PlannerInletExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
