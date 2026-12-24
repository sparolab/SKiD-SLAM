"""Smoke run of the logger without a simulation (ROS 2 twin of the ROS 1 test/smoke/run_smoke.sh + synth_pub.py).

launch/rerun.launch.py starts the real logger; synthetic publishers drive three robots in circles under simulated
time, with map updates, robot1's and robot2's merge states, GBPlanner markers, planned paths and URDFs. The logger
must log its end marker at STOP and leave a non-empty .rrd (no viewer is opened).

The logger needs an interpreter with rerun-sdk, rclpy and skid_rerun: $SKID_RERUN_PYTHON if set, else the test's
own Python. Without one, the tests are skipped (the reason is printed).
"""
import math
import os
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import pytest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParameter
import launch_testing
import launch_testing.actions
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped, Transform
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from skid_msgs.msg import CommergeMapMergeState, CommergeMapUpdate
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

OUT = tempfile.mkdtemp(prefix='skid_rerun_smoke_')
RECORDING = os.path.join(OUT, 'skid.rrd')
STOP_S = 6.0  # the logger's stop_s (ROS 1 SKID_SMOKE_STOP): its end marker is logged there
ROBOTS = ['robot1', 'robot2', 'robot3']
URDF = '''<robot name="box"><link name="base_link"><visual><geometry><box size="0.8 0.5 0.4"/></geometry></visual></link>
<link name="wheel"><visual><geometry><cylinder radius="0.15" length="0.1"/></geometry></visual></link>
<joint name="w" type="continuous"><parent link="base_link"/><child link="wheel"/><origin xyz="0.3 0.3 -0.1" rpy="1.57 0 0"/></joint>
</robot>'''
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def rerun_python():
    """An interpreter that imports rerun, rclpy and skid_rerun, or None."""
    for python in (os.environ.get('SKID_RERUN_PYTHON', ''), sys.executable):
        if not python or not os.path.exists(python):
            continue
        try:
            probe = subprocess.run([python, '-c', 'import rerun, rclpy, skid_rerun'], capture_output=True,
                                   timeout=120)
        except (OSError, subprocess.TimeoutExpired):
            continue
        if probe.returncode == 0:
            return python
    return None


PYTHON = rerun_python()
SKIP_REASON = ('rerun-sdk is not importable ($SKID_RERUN_PYTHON or %s, with rclpy and skid_rerun): the logger '
               'smoke run needs it (README.md, Environment)' % sys.executable)


@pytest.mark.launch_test
def generate_test_description():
    if PYTHON is None:
        print('skid_rerun smoke test skipped: ' + SKIP_REASON)
        return LaunchDescription([launch_testing.actions.ReadyToTest()])
    # rerun.launch.py reads these when it runs (the ROS 1 optenv defaults otherwise)
    for name in ('SKID_RERUN_CONNECT', 'SKID_RERUN_SCENE_MESH', 'SKID_RERUN_TEAM_ESTIMATE', 'SKID_RERUN_LAYOUT',
                 'SKID_PLANNER', 'SKID_NAV', 'SKID_R1_PLANNER', 'SKID_R2_PLANNER', 'SKID_R3_PLANNER',
                 'SKID_R1_NAV', 'SKID_R2_NAV', 'SKID_R3_NAV', 'SKID_R1_PLATFORM', 'SKID_R3_PLATFORM'):
        os.environ.pop(name, None)
    os.environ.update(SKID_RERUN_PYTHON=PYTHON, SKID_RERUN_CACHE=os.path.join(OUT, 'cache'), STOP=str(STOP_S),
                      SKID_R2_PLATFORM='anymal_c')
    share = get_package_share_directory('skid_rerun')
    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'rerun.launch.py')),
            launch_arguments={'scenario': 'garage', 'robot_count': '3', 'log_dir': OUT}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def to_time(t):
    stamp = Time()
    stamp.sec = int(math.floor(t))
    stamp.nanosec = int(round((t - stamp.sec) * 1e9)) % 1000000000
    return stamp


def cloud(frame, pts, stamp):
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
    m.point_step, m.row_step, m.is_dense = 12, 12 * len(pts), True
    m.data = b''.join(struct.pack('<fff', *p) for p in pts)
    return m


def transform(x, y, yaw):
    t = Transform()
    t.translation.x, t.translation.y = float(x), float(y)
    t.rotation.z, t.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


def marker(ns, typ, pts, frame, color=(0.2, 0.8, 1.0), scale=0.1):
    m = Marker()
    m.header.frame_id, m.ns, m.type, m.action = frame, ns, typ, Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = scale
    m.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0)
    m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
    return m


class SyntheticRun:
    """synth_pub.py: three robots driving circles; merge states at 2 and 4 s (STOP is earlier than ROS 1's)."""

    def __init__(self, node):
        self.node = node
        self.clock = node.create_publisher(Clock, '/clock', 1)
        self.pubs = {}
        for r in ROBOTS:
            self.pubs[r] = dict(
                description=node.create_publisher(String, '/%s/robot_description' % r, LATCHED),
                odom=node.create_publisher(Odometry, '/%s/state_estimation' % r, 5),
                map=node.create_publisher(CommergeMapUpdate, '/%s/skid/map_updates' % r, 5),
                state=node.create_publisher(CommergeMapMergeState, '/%s/skid/map_merge/state' % r, LATCHED),
                graph=node.create_publisher(MarkerArray, '/%s/vis/planning_graph' % r, 1),
                path=node.create_publisher(Path, '/%s/gbplanner/planned_path' % r, 1))
            self.pubs[r]['description'].publish(String(data=URDF))
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        t, step, dt = 0.0, 0, 0.05
        while t < 60.0 and not self.stop.is_set():
            t += dt
            step += 1
            now = to_time(t)
            self.clock.publish(Clock(clock=now))
            for i, r in enumerate(ROBOTS):
                frame = r + '/map'
                a = 0.2 * t + i
                x, y = 6 * math.cos(a), 6 * math.sin(a)
                o = Odometry()
                o.header.frame_id, o.header.stamp, o.child_frame_id = frame, now, r + '/base_link'
                o.pose.pose.position.x, o.pose.pose.position.y = x, y
                o.pose.pose.orientation.z = math.sin((a + math.pi / 2) / 2)
                o.pose.pose.orientation.w = math.cos((a + math.pi / 2) / 2)
                self.pubs[r]['odom'].publish(o)
                if step % 20 == 0:
                    pts = [(x + 2 * math.cos(k * 0.3), y + 2 * math.sin(k * 0.3), 0.2 * (k % 5)) for k in range(40)]
                    u = CommergeMapUpdate()
                    u.header.stamp, u.header.frame_id, u.robot_id = now, frame, r
                    u.cloud = cloud(frame, pts, now)
                    u.point_count = len(pts)
                    self.pubs[r]['map'].publish(u)
                    self.pubs[r]['graph'].publish(MarkerArray(markers=[
                        marker('edges', Marker.LINE_LIST, [(x, y, 0), (x + 1, y, 0), (x, y, 0), (x, y + 1, 0)], frame),
                        marker('vertices', Marker.SPHERE_LIST, [(x + 1, y, 0), (x, y + 1, 0)], frame, scale=0.3)]))
                    p = Path()
                    p.header.frame_id, p.header.stamp = frame, now
                    for k in range(5):
                        ps = PoseStamped()
                        ps.pose.position.x, ps.pose.position.y = x + k, y + 0.5 * k
                        ps.pose.orientation.w = 1.0
                        p.poses.append(ps)
                    self.pubs[r]['path'].publish(p)
            if step in (int(2 / dt), int(4 / dt)):
                s = CommergeMapMergeState()
                s.header.stamp, s.anchor_robot = now, 'robot1'
                s.aligned_robots = ['robot1', 'robot2'] + (['robot3'] if t >= 4 else [])
                s.transforms_common_from_local = [transform(0, 0, 0), transform(20, 5, 0.4)] + (
                    [transform(-15, 10, -0.8)] if t >= 4 else [])
                s.all_configured_robots_aligned = t >= 4
                self.pubs['robot1']['state'].publish(s)
                s2 = CommergeMapMergeState()
                s2.header.stamp, s2.anchor_robot = now, 'robot2'
                s2.aligned_robots = ['robot1']
                s2.transforms_common_from_local = [transform(-20, -5, -0.4)]
                self.pubs['robot2']['state'].publish(s2)
            time.sleep(dt / 2)  # sim runs ~2x real time


class SmokeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if PYTHON is None:
            raise unittest.SkipTest(SKIP_REASON)
        rclpy.init()
        cls.node = rclpy.create_node('skid_rerun_smoke_publisher')
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.spin_thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin_thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.try_shutdown()

    def test_logger_writes_a_recording_with_its_end_marker(self, proc_output):
        run = SyntheticRun(self.node)
        # the logger subscribes once rerun is imported and the recording is open
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline and not all(
                self.node.count_subscribers('/%s/state_estimation' % r) > 0 for r in ROBOTS):
            time.sleep(0.1)
        self.assertTrue(all(self.node.count_subscribers('/%s/state_estimation' % r) > 0 for r in ROBOTS),
                        'the logger did not subscribe')
        run.thread.start()
        try:
            proc_output.assertWaitFor('Rerun recording: ' + RECORDING, timeout=30)
            proc_output.assertWaitFor('RUN ENDED at sim', timeout=90)
        finally:
            run.stop.set()
            run.thread.join(timeout=5.0)
        self.assertTrue(os.path.isfile(RECORDING))
        self.assertGreater(os.path.getsize(RECORDING), 0)


@launch_testing.post_shutdown_test()
class SmokeAfterShutdown(unittest.TestCase):
    def test_recording_is_left(self):
        if PYTHON is None:
            self.skipTest(SKIP_REASON)
        self.assertTrue(os.path.isfile(RECORDING), RECORDING)
        self.assertGreater(os.path.getsize(RECORDING), 0)
