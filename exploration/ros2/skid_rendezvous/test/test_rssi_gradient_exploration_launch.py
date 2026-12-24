"""rssi_gradient_exploration_node on synthetic inputs, one robot, wall time, no simulator.

ROS 2 counterpart of the ROS 1 replay test_rssi_viewpoint_cue_ros.py in its smallest setting: the independent mission
(independent_rssi) of robot1 with the fixed anchor anchor_1. The test publishes the robot's origin
(pose_reference_status), its odometry and Sionna link observations whose source stamp is the odometry stamp, and
checks:
  1. the controller log starts with controller_started (the file, since the event is published before the test
     subscribes);
  2. an admitted directed RF record: event actual_directed_RF with history_admitted true, and the arrival sample
     /robot1/rf_arrival_sample (rf_arrival_sample_v1) with the sent level;
  3. the robot is released: /robot1/start_exploration true (fresh pose and a valid RF record);
  4. a record of anchor_1 with the wrong source type fails closed, as --invalid-source-type checks in ROS 1:
     RF_source_contract_failed, and start_exploration goes false.
"""
import json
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
from nav_msgs.msg import Odometry
from skid_msgs.msg import PoseReferenceStatus
from skid_rf_sim.msg import SionnaLinkObservation
from std_msgs.msg import Bool, Int8, String

LOG_DIR = tempfile.mkdtemp(prefix='skid_rendezvous_gradient_test_')
ROBOT = 'robot1'
FRAME = ROBOT + '/map'
LEVEL_DBM = -60.0


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='skid_rendezvous', executable='rssi_gradient_exploration_node', name='rssi_gradient_exploration',
        output='screen', parameters=[{
            'enabled': True, 'log_dir': LOG_DIR, 'independent_rssi': True, 'robot_ids': [ROBOT],
            'rf_source_mode': 'fixed_anchor', 'rf_source_id': 'anchor_1',
            'gradient_guidance_enabled': False, 'active_observation_enabled': False,
            'official_commerge_enabled': False, 'gradient_only_premerge': False,
            'controller_log_size_stop_enabled': False, 'task_time_limit_s': 600.0, 'task_distance_limit_m': 100.0,
            'touch_dbm': -34.0}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {'controller': node}


class GradientExplorationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_rssi_gradient_exploration')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def test_independent_mission(self):
        node = self.node
        events, samples, starts = [], [], []
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subs = [
            node.create_subscription(String, '/rssi_gradient/events', lambda m: events.append(json.loads(m.data)), 500),
            node.create_subscription(String, '/%s/rf_arrival_sample' % ROBOT,
                                     lambda m: samples.append(json.loads(m.data)), 100),
            node.create_subscription(Bool, '/%s/start_exploration' % ROBOT, lambda m: starts.append(m.data), latched)]
        origin_pub = node.create_publisher(PoseReferenceStatus, '/%s/pose_reference_status' % ROBOT, 10)
        odom_pub = node.create_publisher(Odometry, '/%s/state_estimation' % ROBOT, 100)
        rf_pub = node.create_publisher(SionnaLinkObservation, '/sionna_observation/links', 100)
        stop_pub = node.create_publisher(Int8, '/%s/gradient_base_stop' % ROBOT, 10)

        deadline = time.time() + 20
        while time.time() < deadline and not all(
                p.get_subscription_count() > 0 for p in (origin_pub, odom_pub, rf_pub, stop_pub)):
            self.spin_for(0.1)
        for p in (origin_pub, odom_pub, rf_pub, stop_pub):
            self.assertGreater(p.get_subscription_count(), 0, 'the node does not subscribe ' + p.topic_name)

        # 1. the controller log
        with open(os.path.join(LOG_DIR, 'cpp_controller.jsonl')) as log:
            first = json.loads(log.readline())
        self.assertEqual(first['event'], 'controller_started')
        self.assertTrue(first['independent_rssi'])

        origin_stamp = node.get_clock().now().to_msg()
        origin = PoseReferenceStatus()
        origin.header.frame_id = FRAME
        origin.header.stamp = origin_stamp
        origin.robot_id = ROBOT
        origin.pose_reference_mode = 'local_origin'
        origin.local_map_frame = FRAME
        origin.global_pose_available = False
        origin.origin_initialized = True
        origin.origin_epoch = 1
        origin.origin_source_stamp = origin_stamp
        origin.initialization_failure_reason = ''
        for _ in range(3):
            origin_pub.publish(origin)
            self.spin_for(0.1)

        def drive(steps, tx_source_type, until):
            for k in range(steps):
                stamp = node.get_clock().now().to_msg()
                odom = Odometry()
                odom.header.frame_id = FRAME
                odom.header.stamp = stamp
                odom.child_frame_id = ROBOT + '/sensor'
                odom.pose.pose.position.x = 0.02 * drive.step
                odom.pose.pose.orientation.w = 1.0
                odom_pub.publish(odom)
                stop_pub.publish(Int8(data=0))
                self.spin_for(0.03)  # the pose is received before the RF record that refers to it
                rf = SionnaLinkObservation()
                rf.source_stamp = stamp  # measured at the odometry pose
                rf.run_id = 1
                rf.snapshot_id = drive.step
                rf.tx_id = 'anchor_1'
                rf.tx_source_type = tx_source_type
                rf.rx_id = ROBOT
                rf.path_count = 1
                rf.status = 'VALID'
                rf.simulated_rx_power_dbm = LEVEL_DBM
                rf.path_gain_db = LEVEL_DBM
                rf_pub.publish(rf)
                drive.step += 1
                self.spin_for(0.07)
                if until():
                    return True
            return until()
        drive.step = 1

        # 2 and 3. admitted RF, an arrival sample, the release
        def released():
            admitted = any(e.get('event') == 'actual_directed_RF' and e.get('history_admitted') for e in events)
            return admitted and bool(samples) and bool(starts) and starts[-1]
        ok = drive(150, 'fixed_anchor', released)
        rejected = [e.get('reason') for e in events if e.get('event') in ('actual_directed_RF', 'RF_rejected')]
        self.assertTrue(any(e.get('event') == 'actual_directed_RF' and e.get('history_admitted') for e in events),
                        'no admitted RF record; reasons: %s' % rejected[-5:])
        self.assertTrue(samples, 'no /robot1/rf_arrival_sample')
        sample = samples[-1]
        self.assertEqual(sample['schema'], 'rf_arrival_sample_v1')
        self.assertEqual(sample['frame_id'], FRAME)
        self.assertEqual(sample['origin_epoch'], 1)
        self.assertEqual(sample['rf_source_id'], 'anchor_1')
        self.assertAlmostEqual(sample['rssi_dbm'], LEVEL_DBM)
        self.assertTrue(ok and starts[-1], 'start_exploration never became true: %s' % starts[-5:])

        # 4. a record of the selected source with another source type: fail closed
        failed = lambda: any(e.get('event') == 'RF_source_contract_failed' for e in events)  # noqa: E731
        stopped = lambda: failed() and bool(starts) and not starts[-1]  # noqa: E731
        drive(30, 'moving_peer', stopped)
        self.assertTrue(failed(), 'no RF_source_contract_failed event')
        self.assertFalse(starts[-1], 'start_exploration stayed true after the RF source contract failed')
        del subs


@launch_testing.post_shutdown_test()
class GradientExplorationExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
