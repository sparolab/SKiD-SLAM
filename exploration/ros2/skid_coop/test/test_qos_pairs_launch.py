"""Publisher and subscriber QoS agree on every topic that two ported nodes share (exploration/ros2/QOS.md).

The ported ROS 2 nodes are started together, as two robots (robot1, robot2), with the options that create the
endpoints the others connect to: coop_node (both robots), coop_view (both), teammate_crop and map_dump, the link
relay, the RF observer, the rendezvous gradient node and planner inlet, the keyframe adapter, and the four
skid_energy nodes. Not started: the Rerun logger (it only subscribes, needs rerun-sdk and a scene; its topics, depths
and latched subscriptions are checked by skid_rerun's test_logger_contract.py and listed in QOS.md).
The relay creates a delivered topic only with its first message, so the test sends one coop_auction and one
coop_terrain message through it.

Then, from the ROS graph (the QoS each endpoint really has), for every topic with a publisher and a subscription of
these nodes: reliability and durability must be the same. A latched (transient_local) publisher with a volatile
subscription connects, but the subscription misses the last message when it starts later, unlike ROS 1 latching;
such a pair fails unless it is in ALLOWED below, with the reason. Depths may differ (each side's own queue, as in
ROS 1). The test also checks that the pairs it is meant to see were seen, so it cannot pass on an empty graph.
"""
import os
import re
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt8MultiArray

LOG_DIR = tempfile.mkdtemp(prefix='skid_qos_pairs_')
CONFIG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'envs', 'common', 'ros1',
                                      'skid_hardware', 'config', 'coop'))
TEST_NODE = 'qos_pairs_test'

# (topic regex, reason): latched publishers whose volatile subscriptions are intended
ALLOWED = [
    (r'^/robot\d/skid/link/robot\d/[a-z_]+$',
     "the relay's delivered topics are transient_local with depth queue_size (100), not ROS 1's last message only; "
     'the consumers (coop_node, coop_view) take them as a stream and start before the relay forwards anything, so a '
     'late subscription replaying up to 100 old auction or map messages would be the wrong behaviour'),
]

# topics whose publisher-subscription pairs must be seen (both ends are started by this test)
EXPECTED = [
    '/robot1/coop/joined',                      # coop_view -> inlet (latched)
    '/robot1/rf_arrival_hold',                  # inlet -> coop_node, map_dump, gradient node (latched)
    '/robot1/rssi_post_join_guidance',          # inlet -> coop_node, map_dump (latched)
    '/robot1/rssi_guidance_active',             # inlet -> coop_node (latched)
    '/robot1/rssi_viewpoint_cue',               # gradient node -> inlet (latched)
    '/robot1/rssi_anchor_estimate',             # gradient node -> inlet (latched)
    '/robot1/gradient_only_premerge_active',    # gradient node -> inlet (latched)
    '/robot1/rf_arrival_sample',                # gradient node -> inlet
    '/robot1/gbplanner/coop/team_known',        # coop_view -> coop_node
    '/robot1/gbplanner/coop/mate_frame',        # coop_view -> coop_node
    '/robot1/gbplanner/coop/mate',              # coop_view -> coop_node, inlet, teammate_crop
    '/robot1/skid/out/coop_auction',            # coop_node -> relay
    '/robot1/skid/out/coop_known',              # coop_view -> relay
    '/robot1/skid/link/robot2/coop_auction',    # relay -> coop_node
    '/sionna_observation/links',                # RF observer -> coop_node, gradient node
]


def node(package, executable, name, namespace, params, env=None):
    return launch_ros.actions.Node(package=package, executable=executable, name=name, namespace=namespace,
                                   output='screen', parameters=[params], additional_env=env or {})


def coop_node(robot, mate):
    return node('skid_coop', 'coop_node', 'coop_node', robot, {
        'robot': robot, 'mates': mate, 'platform': 'scout', 'config_dir': CONFIG, 'log_dir': LOG_DIR,
        'meet_mode': 'periodic', 'intra_natural': True, 'unreachable_giveback': True,
        'meet_mate_proximity_m': 30.0, 'meet_mate_register': True, 'meet_mate_register_at': 'rssi'})


GRADIENT = {
    'enabled': True, 'rf_source_mode': 'fixed_anchor', 'rf_source_id': 'anchor_1', 'gradient_guidance_enabled': False,
    'active_observation_enabled': False, 'official_commerge_enabled': False, 'raw_gradient_guidance': True,
    'gradient_estimator': 'grid', 'rssi_viewpoint_cue_enabled': True, 'controller_log_size_stop_enabled': False,
    'task_time_limit_s': 600.0, 'task_distance_limit_m': 100.0}


def rf_observer():
    share = get_package_share_directory('skid_rf_sim')
    with open(os.path.join(share, 'config', 'campus_fixed_anchor_three.yaml'), encoding='utf-8') as f:
        config = yaml.safe_load(f)
    config.update(scene_path='/missing/scene.xml', scene_metadata_path='/missing/scene.json',
                  worker_python='/missing/python')
    path = os.path.join(LOG_DIR, 'rf.yaml')
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'observation.launch.py')),
        launch_arguments={'config': path, 'scenario': 'campus', 'propagation_model': 'distance_only',
                          'log_dir': os.path.join(LOG_DIR, 'rf'), 'model_poses_type': 'tf2_msgs/msg/TFMessage'
                          }.items())


@pytest.mark.launch_test
def generate_test_description():
    os.makedirs(os.path.join(LOG_DIR, 'rf'), exist_ok=True)
    os.makedirs(os.path.join(LOG_DIR, 'gradient_a'), exist_ok=True)
    os.makedirs(os.path.join(LOG_DIR, 'gradient_b'), exist_ok=True)
    os.makedirs(os.path.join(LOG_DIR, 'inlet'), exist_ok=True)
    nodes = [
        coop_node('robot1', 'robot2'), coop_node('robot2', 'robot1'),
        node('skid_coop', 'coop_view.py', 'coop_view', 'robot1', {'robot': 'robot1', 'mates': 'robot2', 'log_dir': LOG_DIR}),
        node('skid_coop', 'coop_view.py', 'coop_view', 'robot2', {'robot': 'robot2', 'mates': 'robot1', 'log_dir': LOG_DIR}),
        node('skid_coop', 'teammate_crop.py', 'teammate_crop', 'robot1',
             {'robot': 'robot1', 'platform': 'scout', 'mates': 'robot2', 'log_dir': LOG_DIR}, {'SKID_R2_PLATFORM': 'scout'}),
        node('skid_coop', 'map_dump.py', 'map_dump', 'robot1', {'robot': 'robot1', 'log_dir': LOG_DIR}),
        node('skid_link_relay', 'skid_link_relay_node', 'skid_link_relay', '',
             {'robots': ['robot1', 'robot2'], 'link_log': os.path.join(LOG_DIR, 'link_log.csv')}),
        rf_observer(),
        # the gradient node twice: independent RSSI (rf_arrival_hold in, the cue and the anchor estimate out) and
        # the gradient-only pre-merge phase of robot1 (gradient_only_premerge_active, the cue, rf_arrival_sample)
        node('skid_rendezvous', 'rssi_gradient_exploration_node', 'rssi_gradient_independent', '',
             dict(GRADIENT, log_dir=os.path.join(LOG_DIR, 'gradient_a'), independent_rssi=True, robot_ids=['robot1'],
                  gradient_only_premerge=False, anchor_estimate_enabled=True, touch_dbm=-34.0)),
        node('skid_rendezvous', 'rssi_gradient_exploration_node', 'rssi_gradient_premerge', '',
             dict(GRADIENT, log_dir=os.path.join(LOG_DIR, 'gradient_b'), independent_rssi=False, robot_id='robot1',
                  robot_ids=['robot1'], gradient_only_premerge=True, run_until_merged=True)),
        node('skid_rendezvous', 'rssi_planner_inlet_node', 'rssi_planner_inlet', 'robot1', {
            'robot': 'robot1', 'frame_id': 'robot1/map', 'rssi_source_mode': 'fixed_anchor',
            'rssi_source_id': 'anchor_1', 'independent_rssi': False, 'rf_arrival_hold_dbm': '-50',
            'target_enabled': True, 'guide_until_team_joined': True, 'team': 'robot1,robot2',
            'whole_team_rendezvous': True, 'log_dir': os.path.join(LOG_DIR, 'inlet')}),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('skid_keyframe'), 'launch', 'adapter.launch.py')),
            launch_arguments={'robot': 'robot1', 'descriptor': 'solid'}.items()),
        node('skid_energy', 'energy_waypoint_mux', 'energy_waypoint_mux', 'robot1', {
            'pose_reference_mode': 'global_known', 'expected_navigation_frame': 'map',
            'cooperative_waypoint_topic': 'mtare/waypoint', 'cooperative_commit_topic': '/fleet/mtare/commit',
            'cooperative_ack_topic': 'mtare/waypoint_mux_switched'}),
        node('skid_energy', 'stop_arbiter_node', 'stop_arbiter', 'robot1', {'battery_enabled': True}),
        node('skid_energy', 'speed_arbiter_node', 'speed_arbiter', 'robot1', {}),
        node('skid_energy', 'tare_exploration_input_gate', 'tare_exploration_input_gate', 'robot1', {}),
    ]
    return launch.LaunchDescription(nodes + [launch_testing.actions.ReadyToTest()]), {}


def name(info):
    return (info.node_namespace.rstrip('/') + '/' + info.node_name).replace('//', '/')


class QosPairs(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(TEST_NODE)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def pairs(self):
        out = []
        for topic, _ in self.node.get_topic_names_and_types():
            if topic in ('/parameter_events', '/rosout'):  # rclcpp/rclpy's own, the same everywhere
                continue
            pubs = [p for p in self.node.get_publishers_info_by_topic(topic) if p.node_name != TEST_NODE]
            subs = [s for s in self.node.get_subscriptions_info_by_topic(topic) if s.node_name != TEST_NODE]
            out += [(topic, p, s) for p in pubs for s in subs]
        return out

    def test_qos_pairs(self):
        # one message through the relay on two link topics, so that it creates their delivered publishers
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        out = [self.node.create_publisher(UInt8MultiArray, '/robot2/skid/out/%s' % n, qos)
               for n in ('coop_auction', 'coop_terrain')]
        deadline = time.time() + 60
        while time.time() < deadline:
            self.spin_for(0.5)
            for p in out:
                if p.get_subscription_count() > 0:
                    p.publish(UInt8MultiArray(data=[0]))
            seen = {t for t, _, _ in self.pairs()}
            if all(t in seen for t in EXPECTED):
                break
        self.spin_for(3.0)  # late endpoints (conditional subscriptions, the relay's discovery)
        pairs = self.pairs()
        seen = {t for t, _, _ in pairs}
        self.assertEqual([t for t in EXPECTED if t not in seen], [], 'pairs not seen')

        bad, allowed, rows = [], [], set()
        for topic, p, s in pairs:
            pr, sr = p.qos_profile.reliability, s.qos_profile.reliability
            pd, sd = p.qos_profile.durability, s.qos_profile.durability
            rows.add((topic, name(p), name(s), pr.name, pd.name, sr.name, sd.name))
            if pr == sr and pd == sd:
                continue
            what = '%s: %s (%s, %s) -> %s (%s, %s)' % (topic, name(p), pr.name, pd.name, name(s), sr.name, sd.name)
            latched_to_volatile = (pr == sr and pd == DurabilityPolicy.TRANSIENT_LOCAL and
                                   sd == DurabilityPolicy.VOLATILE)
            if latched_to_volatile and any(re.match(rx, topic) for rx, _ in ALLOWED):
                allowed.append(what)
            else:
                bad.append(what)
        print('%d publisher-subscription pairs on %d topics' % (len(rows), len({r[0] for r in rows})))
        for r in sorted(rows):
            print('  %s  %s -> %s  pub %s/%s  sub %s/%s' % r)
        print('allowed (latched -> volatile, see ALLOWED): %d' % len(allowed))
        for a in allowed:
            print('  ' + a)
        self.assertEqual(bad, [], 'QoS of publisher and subscription differ')


@launch_testing.post_shutdown_test()
class QosPairsExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        # the nodes stop on SIGINT; a node that died at start shows here
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
