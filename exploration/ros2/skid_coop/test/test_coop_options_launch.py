"""coop_node (ROS 2): the parameters and inputs the ROS 1 node gained with the route recheck, the region fence and the
drone's stuck word: no_route_giveback, ignore_empty_ok, no_motion_giveback, log_dropped, fence_area (with the start
pose), stuck_word. Same names and defaults as ROS 1 (all off).

Three nodes on simulated time, each with the teammate robot2:
  /robot1  all six set, a fence of four points
  /robot3  none set (the defaults)
  /robot4  a fence of two points: the node refuses to start, as in ROS 1
Checked: the start line, which subscriptions exist and their QoS, the events stuck / stuck_end after aerial/stuck, the
event dropped_groups after a round, and what coop_node.launch.py makes of the SKID_* variables.
Not checked here: a give-back after gbplanner/no_route or without motion, and what a path on gbplanner/trajectory
changes; those rules are SKiD core's (core/test), the same sources in ROS 1 and ROS 2.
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
import launch_testing.asserts
import pytest
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Transform, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from skid_msgs.msg import CommergeMapMergeState
from std_msgs.msg import Bool

LOG_DIR = tempfile.mkdtemp(prefix='skid_coop_options_')
REPO_EXPLORATION = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
CONFIG = os.path.join(REPO_EXPLORATION, 'ros1', 'skid_hardware', 'config', 'coop')
SCENE_FENCE = os.path.join(REPO_EXPLORATION, 'envs', 'gazebo', 'ros1', 'config', 'scene_fence.yaml')
CONFIGS = os.path.join(REPO_EXPLORATION, 'configs')
# four points with no symmetry: a wrong sign, a swapped x and y or a wrong rotation gives other numbers
SQUARE = [-50.0, -40.0, 60.0, -30.0, 70.0, 80.0, -20.0, 90.0]
REFUSAL = 'fence_area needs at least three points and the start pose'
ALL_ON = {'no_route_giveback': True, 'ignore_empty_ok': True, 'no_motion_giveback': True, 'log_dropped': True,
          'stuck_word': True, 'fence_area': SQUARE, 'fence_spawn_x': 1.0, 'fence_spawn_y': 2.0, 'fence_spawn_yaw': 0.5}
NEW_TOPICS = ('gbplanner/no_route', 'gbplanner_status', 'gbplanner/trajectory', 'aerial/stuck')


def node(robot, extra):
    params = {'robot': robot, 'mates': 'robot2', 'platform': 'scout', 'config_dir': CONFIG, 'log_dir': LOG_DIR,
              'use_sim_time': True, 'release_on_arrival': True}
    params.update(extra)
    return launch_ros.actions.Node(package='skid_coop', executable='coop_node', name='coop_node', namespace=robot,
                                   output='screen', parameters=[params])


@pytest.mark.launch_test
def generate_test_description():
    # refused, as the ROS 1 node refuses a list of two points or a missing start pose; the odd count exists only with
    # the flat form of ROS 2
    refused = {'two points': node('robot4', {'fence_area': SQUARE[:4], 'fence_spawn_x': 0.0}),
               'odd count': node('robot5', {'fence_area': SQUARE[:7], 'fence_spawn_x': 0.0}),
               'no start pose': node('robot6', {'fence_area': SQUARE, 'fence_spawn_y': 2.0, 'fence_spawn_yaw': 0.5})}
    return launch.LaunchDescription([
        node('robot1', ALL_ON),
        node('robot3', {}),
        node('robot7', {'fence_area': [int(v) for v in SQUARE], 'fence_spawn_x': 1, 'fence_spawn_y': 2.0, 'fence_spawn_yaw': 0.5}),
        *refused.values(),
        launch_testing.actions.ReadyToTest()]), {'refused': refused}


def fence_line(proc_output, robot):
    """The points the node printed for its fence: [(x, y), ...] in its start frame."""
    import re
    for out in proc_output:
        text = out.text.decode() if isinstance(out.text, bytes) else out.text
        for line in text.splitlines():
            if 'region fence in this robot' in line and '[%s.coop_node]' % robot in line:
                return [(float(a), float(b)) for a, b in re.findall(r'\((-?[0-9.]+), (-?[0-9.]+)\)', line)]
    return None


def stamp(t):
    return Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


def events(robot):
    path = os.path.join(LOG_DIR, 'coop_cbba_%s.jsonl' % robot)
    if not os.path.isfile(path):
        return []
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


class CoopOptionsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_coop_options')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_fence_in_the_start_frame(self, proc_output):
        # the values, not only the count: world points minus the start position, turned by minus the start yaw
        import math
        x0, y0, yaw = 1.0, 2.0, 0.5
        want = []
        for x, y in zip(SQUARE[0::2], SQUARE[1::2]):
            dx, dy = x - x0, y - y0
            want.append((math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy))
        self.assertAlmostEqual(want[1][0], 59.0 * math.cos(0.5) - 32.0 * math.sin(0.5))   # the formula written out once
        for robot in ('robot1', 'robot7'):   # decimals, and the same numbers as integers
            got = None
            end = time.time() + 30.0
            while time.time() < end and got is None:
                got = fence_line(proc_output, robot)
                time.sleep(0.2)
            self.assertIsNotNone(got, '%s printed no fence' % robot)
            self.assertEqual(len(got), 4)
            for g, w in zip(got, want):
                self.assertAlmostEqual(g[0], w[0], delta=6e-4)
                self.assertAlmostEqual(g[1], w[1], delta=6e-4)
        self.assertIsNone(fence_line(proc_output, 'robot3'))

    def test_options(self):
        n = self.node
        clock = n.create_publisher(Clock, '/clock', 10)
        pubs = {}
        for r in ('robot1', 'robot3'):
            pubs[r] = dict(
                odom=n.create_publisher(Odometry, '/%s/gbplanner/odometry' % r, 20),
                merge=n.create_publisher(CommergeMapMergeState, '/%s/skid/map_merge/state' % r, 5),
                frame=n.create_publisher(TransformStamped, '/%s/gbplanner/coop/mate_frame' % r, 20),
                stuck=n.create_publisher(Bool, '/%s/aerial/stuck' % r, 5))
        t = [100.0]

        def step(seconds, publish=None):
            end = t[0] + seconds
            while t[0] < end - 1e-9:
                t[0] = round(t[0] + 0.1, 3)
                clock.publish(Clock(clock=stamp(t[0])))
                for r in pubs:
                    o = Odometry()
                    o.header.stamp, o.header.frame_id = stamp(t[0]), '%s/map' % r
                    o.pose.pose.orientation.w = 1.0
                    pubs[r]['odom'].publish(o)
                self.spin(0.03)
            if publish:
                for r in pubs:
                    publish(r)
                self.spin(0.3)

        deadline = time.time() + 30
        while time.time() < deadline and not (all(p['merge'].get_subscription_count() > 0 for p in pubs.values()) and
                                              pubs['robot1']['stuck'].get_subscription_count() > 0):
            self.spin(0.1)
        step(1.0)

        # the subscriptions: with the options all four, each reliable and volatile (QOS.md); without them none
        for topic in NEW_TOPICS:
            infos = n.get_subscriptions_info_by_topic('/robot1/' + topic)
            self.assertEqual([i.node_name for i in infos], ['coop_node'], topic)
            self.assertEqual(infos[0].qos_profile.reliability, ReliabilityPolicy.RELIABLE, topic)
            self.assertEqual(infos[0].qos_profile.durability, DurabilityPolicy.VOLATILE, topic)
            self.assertEqual(n.get_subscriptions_info_by_topic('/robot3/' + topic), [], topic)

        def merge(r):
            m = CommergeMapMergeState()
            m.header.stamp = stamp(t[0])
            m.anchor_robot = r
            m.aligned_robots = [r, 'robot2']
            m.local_map_frames = ['%s/map' % r, 'robot2/map']
            m.transforms_common_from_local = [Transform(), Transform()]
            for tr in m.transforms_common_from_local:
                tr.rotation.w = 1.0
            m.accepted_alignment_count = 1
            pubs[r]['merge'].publish(m)
            f = TransformStamped()
            f.header.stamp, f.header.frame_id, f.child_frame_id = stamp(t[0]), 'robot2/map', '%s/map' % r
            f.transform.rotation.w = 1.0
            pubs[r]['frame'].publish(f)

        step(0.5, merge)
        step(2.0)
        step(1.0, lambda r: pubs[r]['stuck'].publish(Bool(data=True)))
        step(2.0)
        step(1.0, lambda r: pubs[r]['stuck'].publish(Bool(data=False)))
        step(35.0)   # past fusion_wait_s: the meeting's auction, a round

        ev = {r: events(r) for r in pubs}
        start = {r: [e for e in ev[r] if e['event'] == 'start'] for r in pubs}
        for r in pubs:
            self.assertEqual(len(start[r]), 1, r)
        on, off = start['robot1'][0]['data'], start['robot3'][0]['data']
        # as the ROS 1 node: the two words appear only when set, the fence as its number of points
        self.assertEqual(on.get('no_route_giveback'), True)
        self.assertEqual(on.get('ignore_empty_ok'), True)
        self.assertEqual(on.get('region_fence_points'), 4)
        for key in ('no_route_giveback', 'ignore_empty_ok', 'region_fence_points'):
            self.assertNotIn(key, off)

        names = {r: [e['event'] for e in ev[r]] for r in pubs}
        # the stuck word: heard only with stuck_word
        self.assertIn('stuck', names['robot1'])
        self.assertIn('stuck_end', names['robot1'])
        self.assertLess(names['robot1'].index('stuck'), names['robot1'].index('stuck_end'))
        self.assertNotIn('stuck', names['robot3'])
        self.assertNotIn('stuck_end', names['robot3'])
        # the dropped groups: one line after each round's line, only with log_dropped
        for r in pubs:
            self.assertIn('round', names[r], r)
        rounds = [i for i, name in enumerate(names['robot1']) if name == 'round']
        for i in rounds:
            self.assertEqual(names['robot1'][i + 1], 'dropped_groups')
        dropped = [e['data'] for e in ev['robot1'] if e['event'] == 'dropped_groups']
        self.assertEqual(len(dropped), len(rounds))
        for d in dropped:
            self.assertEqual(d['columns'], ['why', 'cells', 'gain_m3', 'x', 'y', 'way_m'])
            for key in ('round', 'min_gain_m3', 'min_cells', 'cells_no_way', 'cells_outside_fence', 'small_gain',
                        'few_cells', 'groups'):
                self.assertIn(key, d)
        self.assertNotIn('dropped_groups', names['robot3'])


class LaunchSetsTheOptions(unittest.TestCase):
    """coop_node.launch.py: the same variables as the coop_node block of skid_robot.launch (ROS 1), set only when on."""
    VARIABLES = {'SKID_COOP_NO_MOTION_GIVEBACK': 'no_motion_giveback', 'SKID_AERIAL_ESCAPE_BY_TIME': 'stuck_word',
                 'SKID_COOP_IGNORE_EMPTY_OK': 'ignore_empty_ok', 'SKID_COOP_LOG_DROPPED': 'log_dropped',
                 'SKID_ROUTE_RECHECK': 'no_route_giveback'}

    def setUp(self):
        import importlib.util
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('skid_coop'), 'launch', 'coop_node.launch.py')
        spec = importlib.util.spec_from_file_location('coop_node_launch', path)
        self.mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mod)
        self.names = list(self.VARIABLES) + ['SKID_COOP_REGION_FENCE', 'SKID_R1_X', 'SKID_R1_Y', 'SKID_R1_YAW']
        self.old = {k: os.environ.get(k) for k in self.names}

    def tearDown(self):
        for k, v in self.old.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v

    def test_variables(self):
        for k in self.names:
            os.environ.pop(k, None)
        p = self.mod.coop_params('robot1', '1', 'robot2', 'scout', '', CONFIG)
        for name in self.VARIABLES.values():
            self.assertNotIn(name, p)
        for variable, name in self.VARIABLES.items():
            os.environ[variable] = 'off'
            self.assertNotIn(name, self.mod.coop_params('robot1', '1', 'robot2', 'scout', '', CONFIG), variable)
            os.environ[variable] = 'on'
            p = self.mod.coop_params('robot1', '1', 'robot2', 'scout', '', CONFIG)
            self.assertIs(p.get(name), True, variable)
            others = [n for n in self.VARIABLES.values() if n != name and n in p]
            self.assertEqual(others, [], variable)
            os.environ.pop(variable)

    def test_values(self):
        """check_values: what scripts/run_scene.sh refuses before a ROS 1 run, with its sentences."""
        whole = dict(os.environ)
        try:
            for k in [k for k in os.environ if k.startswith('SKID_')]:
                del os.environ[k]
            self.mod.check_values()  # nothing set: every default passes
            switches = self.mod.SWITCHES + self.mod.NEED_MEET + self.mod.NEED_RELEASE
            self.assertEqual(len(set(switches)), len(switches))
            for name in switches:
                for value in ('true', 'ON', '1', 'yes', ''):
                    os.environ[name] = value
                    with self.assertRaisesRegex(RuntimeError, '^%s must be on or off[.]$' % name, msg=value):
                        self.mod.check_values()
                os.environ[name] = 'off'
                self.mod.check_values()
                del os.environ[name]
            # every switch the launch file reads is in the lists (a new _on() must not escape the check)
            import re
            with open(self.mod.__file__) as f:
                text = f.read()
            # _on('NAME') and the (variable, parameter) pairs of the "set only when on" table
            read = set(re.findall(r"_on\('(SKID_[A-Z0-9_]+)'\)", text)) | set(
                re.findall(r"(?<!_env)\('(SKID_[A-Z0-9_]+)', '[a-z_]+'\)", text))
            self.assertGreater(len(read), 30)
            self.assertEqual(sorted(read - set(switches)), [])

            def refused(env, sentence):
                for k in [k for k in os.environ if k.startswith('SKID_')]:
                    del os.environ[k]
                os.environ.update(env)
                with self.assertRaises(RuntimeError, msg=env) as caught:
                    self.mod.check_values()
                self.assertEqual(str(caught.exception), sentence)

            def passes(env):
                for k in [k for k in os.environ if k.startswith('SKID_')]:
                    del os.environ[k]
                os.environ.update(env)
                self.mod.check_values()

            flow = {'SKID_COOP_CBBA': 'on', 'SKID_GB_COOP': 'on', 'SKID_MEET': 'periodic'}
            refused({'SKID_GB_COOP': 'true'}, 'SKID_GB_COOP must be off, on or release.')
            refused({'SKID_MEET': 'on'}, 'SKID_MEET must be off, periodic or opportunistic.')
            refused({'SKID_MEET_MATE_REGISTER_AT': 'near'}, 'SKID_MEET_MATE_REGISTER_AT must be closest, distance or rssi.')
            refused({'SKID_MEET_MATE_PROXIMITY_M': '-1'}, 'SKID_MEET_MATE_PROXIMITY_M must be a number of metres (0 = off).')
            refused({'SKID_MEET_MATE_REGISTER_M': '0'}, 'SKID_MEET_MATE_REGISTER_M must be a number of metres above 0.')
            refused({'SKID_MEET_MATE_REGISTER_DBM': 'low'}, 'SKID_MEET_MATE_REGISTER_DBM must be a level in dBm (e.g. -40).')
            refused({'SKID_COOP_UNREACHABLE_MARGIN_M': 'x'}, 'SKID_COOP_UNREACHABLE_MARGIN_M must be a number >= 0 (metres).')
            refused({'SKID_COOP_REGION_FENCE': 'on'}, 'SKID_COOP_REGION_FENCE=on needs SKID_SCENE_FENCE=on (the same area).')
            passes({'SKID_COOP_REGION_FENCE': 'on', 'SKID_SCENE_FENCE': 'on'})
            refused({'SKID_COOP_IDLE_ROUND': 'on'}, 'SKID_COOP_IDLE_ROUND=on needs SKID_COOP_CBBA=on.')
            refused({'SKID_MEET': 'periodic', 'SKID_COOP_CBBA': 'on'}, 'SKID_MEET=periodic needs SKID_COOP_CBBA=on and SKID_GB_COOP=on.')
            passes(flow)
            refused({'SKID_COOP_FIRST_AUCTION_WHOLE_TEAM': 'on'}, 'SKID_COOP_FIRST_AUCTION_WHOLE_TEAM=on needs SKID_COOP_CBBA=on.')
            for name in self.mod.NEED_MEET:
                refused({name: 'on'}, '%s=on needs SKID_MEET=periodic.' % name)
                passes(dict(flow, **{name: 'on'}))
            for name in self.mod.NEED_RELEASE:
                refused({name: 'on'}, '%s=on needs SKID_COOP_RELEASE_ON_ARRIVAL=on.' % name)
                passes(dict(flow, SKID_COOP_RELEASE_ON_ARRIVAL='on', **{name: 'on'}))
            refused({'SKID_MEET_MATE_REGISTER': 'on'},
                    'SKID_MEET_MATE_REGISTER=on needs SKID_MEET_MATE_PROXIMITY_M > 0 (it is the proximity meeting that registers).')
            register = dict(flow, SKID_MEET_MATE_REGISTER='on', SKID_MEET_MATE_PROXIMITY_M='30')
            passes(register)
            refused(dict(register, SKID_MEET_APPROACH='on'),
                    'SKID_MEET_APPROACH=on needs SKID_MEET=periodic, SKID_MEET_MATE_REGISTER=on and '
                    'SKID_MEET_MATE_REGISTER_AT=distance or rssi.')
            passes(dict(register, SKID_MEET_APPROACH='on', SKID_MEET_MATE_REGISTER_AT='rssi'))
            refused({'SKID_MEET_MATE_REGISTER_AT': 'rssi'},
                    "SKID_MEET_MATE_REGISTER_AT=rssi needs SKID_MEET_MATE_REGISTER=on (it is that meeting's request).")
            refused({'SKID_AERIAL_ESCAPE_BY_TIME': 'on'}, 'SKID_AERIAL_ESCAPE_BY_TIME=on needs SKID_AERIAL_RIM_ESCAPE=on.')
            passes({'SKID_AERIAL_ESCAPE_BY_TIME': 'on', 'SKID_AERIAL_RIM_ESCAPE': 'on'})

            # every profile of the repository passes: the checks refuse no value a run is started with
            import glob
            profiles = sorted(glob.glob(os.path.join(CONFIGS, '*.env')))
            self.assertGreaterEqual(len(profiles), 5)
            for path in profiles:
                env = {}
                with open(path) as f:
                    for line in f:
                        m = re.match(r'^(?:export\s+)?(SKID_[A-Z0-9_]+)\s*\??=\s*([^#\s]*)', line)
                        if m:
                            env[m.group(1)] = m.group(2).strip('"\'')
                self.assertTrue(env, path)
                passes(env)
        finally:
            os.environ.clear()
            os.environ.update(whole)

    def fence_files(self):
        # a point with a height: x and y are taken, as the ROS 1 node takes area[i][0] and area[i][1]
        def params(text):
            with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
                f.write(text)
            try:
                return self.mod.fence_params(f.name, '0 0 0')
            finally:
                os.unlink(f.name)
        p = params('fence_area: [[1, 2, 9.5], [3.5, 4, 9.5], [5, 6, 9.5], [7, 8, 9.5]]\n')
        self.assertEqual(p['fence_area'], [1.0, 2.0, 3.5, 4.0, 5.0, 6.0, 7.0, 8.0])
        self.assertTrue(all(isinstance(v, float) for v in p['fence_area']))
        for text, why in (('fence_area: [[1, 2], [3, 4]]\n', 'at least three points'),
                          ('fence_area: []\n', 'at least three points'),
                          ('fence_area: [[1, 2], [3], [5, 6]]\n', 'every point of fence_area needs x and y'),
                          ('fence_area: [1, 2, 3, 4, 5, 6]\n', 'every point of fence_area needs x and y'),
                          ('fence_area: [[1, 2], [a, 4], [5, 6]]\n', 'every point of fence_area needs x and y')):
            with self.assertRaisesRegex(RuntimeError, why, msg=text):
                params(text)

    def test_fence(self):
        import yaml
        with open(SCENE_FENCE) as f:
            area = yaml.safe_load(f)['fence_area']
        os.environ.pop('SKID_COOP_REGION_FENCE', None)
        self.assertEqual(self.mod.fence_params(SCENE_FENCE, '1 2 0.5'), {})
        self.assertEqual(self.mod.fence_params('', ''), {})
        os.environ['SKID_COOP_REGION_FENCE'] = 'on'
        # ROS 1 loads the scene's fence whenever the variable is on: on without a file, or without a pose, is refused
        with self.assertRaisesRegex(RuntimeError, 'SKID_COOP_REGION_FENCE=on needs fence_file'):
            self.mod.fence_params('', '1 2 0.5', '1')
        for k in ('SKID_R1_X', 'SKID_R1_Y', 'SKID_R1_YAW'):
            os.environ.pop(k, None)
        with self.assertRaisesRegex(RuntimeError, 'needs this robot.s start pose'):
            self.mod.fence_params(SCENE_FENCE, '', '1')
        os.environ.update(SKID_R1_X='3', SKID_R1_Y='-4')
        with self.assertRaisesRegex(RuntimeError, 'needs this robot.s start pose'):
            self.mod.fence_params(SCENE_FENCE, '', '1')
        os.environ['SKID_R1_YAW'] = '0.25'   # the pose from the variables, as hercules_three.launch (ROS 1) takes it
        p = self.mod.fence_params(SCENE_FENCE, '', '1')
        self.assertEqual((p['fence_spawn_x'], p['fence_spawn_y'], p['fence_spawn_yaw']), (3.0, -4.0, 0.25))
        p = self.mod.fence_params(SCENE_FENCE, '1 2 0.5', '1')   # the argument goes before the variables
        self.fence_files()
        self.assertEqual(p['fence_area'], [float(v) for point in area for v in point])
        self.assertEqual(len(p['fence_area']), 2 * len(area))
        self.assertTrue(all(isinstance(v, float) for v in p['fence_area']))
        self.assertEqual((p['fence_spawn_x'], p['fence_spawn_y'], p['fence_spawn_yaw']), (1.0, 2.0, 0.5))
        with self.assertRaisesRegex(RuntimeError, 'fence_spawn must be "x y yaw"'):
            self.mod.fence_params(SCENE_FENCE, '1 2')


@launch_testing.post_shutdown_test()
class CoopOptionsExit(unittest.TestCase):
    def test_exit_codes(self, proc_info, refused):
        # each refused node ends by itself with code 1 (main's catch), and writes no start line
        for (why, action), robot in zip(refused.items(), ('robot4', 'robot5', 'robot6')):
            self.assertEqual(proc_info[action].returncode, 1, why)
            self.assertEqual([e for e in events(robot) if e['event'] == 'start'], [], why)
        for info in proc_info:
            if info.action not in refused.values():
                self.assertIn(info.returncode, (0, -2, -15), info.process_name)

    def test_refusal_message(self, proc_output, refused):
        # the reason, in the ROS 1 node's words: a crash for another reason does not pass
        for why, action in refused.items():
            launch_testing.asserts.assertInStderr(proc_output, 'coop_node: ' + REFUSAL, action, output_filter=None)
