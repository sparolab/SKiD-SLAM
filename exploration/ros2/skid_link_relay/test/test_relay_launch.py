"""Three fake robots publish keyframes (broadcast) and scan requests to r2 (directed) through the relay node.

ROS 2 twin of the ROS 1 rostest test/relay.test + test_relay.py: the fan-out, that no other topic is forwarded, and
link_log.csv. Bytes are the received CDR size of std_msgs/String here (padded to 4 bytes) (ROS 1: 4-byte length + characters);
the file's first line is a comment that says so.
"""
import csv
import itertools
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from std_msgs.msg import String

ROBOTS = ['r1', 'r2', 'r3']
CONTRACT = ['keyframe', 'transform', 'coop_known', 'coop_self'] + \
    [p + b for p in ('scan_req_to_', 'scan_resp_to_') for b in ROBOTS]
N = 3
LINK_LOG = os.path.join(tempfile.mkdtemp(prefix='skid_link_relay_test_'), 'link_log.csv')


@pytest.mark.launch_test
def generate_test_description():
    relay = launch_ros.actions.Node(
        package='skid_link_relay', executable='skid_link_relay_node', name='skid_link_relay', output='screen',
        parameters=[{'robots': ROBOTS, 'link_log': LINK_LOG}])
    return launch.LaunchDescription([relay, launch_testing.actions.ReadyToTest()]), {'relay': relay}


class RelayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_relay')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_fanout(self):
        node = self.node
        got = {}
        inbox_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def recorder(topic):
            return lambda m: got.setdefault(topic, []).append(m.data)

        # Every delivered topic the relay could create, contract names and the decoys.
        names = CONTRACT + ['foo', 'scan_req', 'scan_resp']
        topics = ['/%s/skid/link/%s/%s' % (b, a, n) for a, b in itertools.permutations(ROBOTS, 2) for n in names]
        topics += ['/%s/skid/link/%s/%s' % (a, a, n) for a in ROBOTS for n in names]
        subs = [node.create_subscription(String, t, recorder(t), inbox_qos) for t in topics]

        sends = [('r1', 'keyframe'), ('r2', 'keyframe'), ('r3', 'keyframe'),
                 ('r1', 'scan_req_to_r2'), ('r3', 'scan_req_to_r2')]
        decoys = [('r1', 'foo'), ('r2', 'scan_req_to_r2'), ('r3', 'scan_resp_to_r3')]
        pubs = {s: node.create_publisher(String, '/%s/skid/out/%s' % s, 10) for s in sends + decoys}
        local = node.create_publisher(String, '/r1/skid/scan_req', 10)  # robot-local, never relayed

        deadline = time.time() + 20
        while time.time() < deadline and not all(pubs[s].get_subscription_count() > 0 for s in sends):
            self.spin_for(0.1)
        self.spin_for(1.0)  # decoys would have been found by now too
        for s in sends:
            self.assertGreater(pubs[s].get_subscription_count(), 0, 'relay does not subscribe %s' % (s,))
        for s in decoys:
            self.assertEqual(pubs[s].get_subscription_count(), 0, 'relay subscribes %s' % (s,))
        self.assertEqual(local.get_subscription_count(), 0)

        for i in range(N):
            for s in sends + decoys:
                pubs[s].publish(String(data='%s/%s/%d' % (s[0], s[1], i)))
            local.publish(String(data='local/%d' % i))
            self.spin_for(0.4)
        self.spin_for(2.0)

        expected = {}
        for a in ROBOTS:
            for b in ROBOTS:
                if a != b:
                    expected['/%s/skid/link/%s/keyframe' % (b, a)] = ['%s/keyframe/%d' % (a, i) for i in range(N)]
        for a in ('r1', 'r3'):
            expected['/r2/skid/link/%s/scan_req_to_r2' % a] = ['%s/scan_req_to_r2/%d' % (a, i) for i in range(N)]
        self.assertEqual(got, expected)

        # Only these delivered topics have a publisher (the relay's).
        link_topics = {t for t, _ in node.get_topic_names_and_types()
                       if '/skid/link/' in t and node.count_publishers(t) > 0}
        self.assertEqual(link_topics, set(expected))

        with open(LINK_LOG) as f:
            lines = f.read().splitlines(True)
        # the first line says what the bytes are (ROS 2 serialized size, not comparable with ROS 1), then the CSV
        self.assertTrue(lines[0].startswith('# skid_link_relay (ROS 2): bytes = ROS 2 serialized (CDR) size'), lines[0])
        self.assertIn('not comparable with the bytes of a ROS 1 run', lines[0])
        self.assertEqual(sum(1 for line in lines if line.startswith('#')), 1)
        rows = list(csv.DictReader(line for line in lines if not line.startswith('#')))
        self.assertEqual(len(rows), 3 * 2 * N + 2 * N)
        self.assertEqual(list(rows[0].keys()), ['t', 'src', 'dst', 'name', 'bytes', 'delivered'])
        self.assertTrue(all(r['delivered'] == '1' for r in rows))
        pairs = sorted((r['src'], r['dst'], r['name']) for r in rows)
        want = sorted([(a, b, 'keyframe') for a, b in itertools.permutations(ROBOTS, 2)] * N +
                      [(a, 'r2', 'scan_req_to_r2') for a in ('r1', 'r3')] * N)
        self.assertEqual(pairs, want)
        for r in rows:  # the CDR size of the std_msgs/String the robot sent, as received (padded to 4 bytes)
            cdr = len(serialize_message(String(data='%s/%s/0' % (r['src'], r['name']))))
            self.assertEqual(int(r['bytes']), (cdr + 3) // 4 * 4)
        for s in subs:
            node.destroy_subscription(s)


class LaunchFileValues(unittest.TestCase):
    """skid_link_relay.launch.py refuses what ROS 1's run script refuses, with its sentences."""

    def test_values(self):
        import importlib.util
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('skid_link_relay'), 'launch', 'skid_link_relay.launch.py')
        spec = importlib.util.spec_from_file_location('relay_launch', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        self.assertIs(mod.switch('SKID_COOP_ASK_MISSING', {}), False)
        self.assertIs(mod.switch('SKID_COOP_ASK_MISSING', {'SKID_COOP_ASK_MISSING': 'off'}), False)
        self.assertIs(mod.switch('SKID_COOP_ASK_MISSING', {'SKID_COOP_ASK_MISSING': 'on'}), True)
        for value in ('true', 'ON', '1', ''):
            with self.assertRaisesRegex(RuntimeError, 'SKID_COOP_ASK_MISSING must be on or off[.]$', msg=value):
                mod.switch('SKID_COOP_ASK_MISSING', {'SKID_COOP_ASK_MISSING': value})
        mod.check_link_mode('ideal', {})
        mod.check_link_mode('rssi', {})
        mod.check_link_mode('rssi', {'SKID_RF_MODEL': 'distance_only'})
        mod.check_link_mode('ideal', {'SKID_RF_MODEL': 'sionna'})
        for value in ('RSSI', 'on', ''):
            with self.assertRaisesRegex(RuntimeError, 'SKID_RELAY_LINK_MODE must be ideal or rssi[.]$', msg=value):
                mod.check_link_mode(value, {})
        with self.assertRaisesRegex(RuntimeError, 'SKID_RF_MODEL must be distance_only[.]$'):
            mod.check_link_mode('rssi', {'SKID_RF_MODEL': 'sionna'})


@launch_testing.post_shutdown_test()
class RelayExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
