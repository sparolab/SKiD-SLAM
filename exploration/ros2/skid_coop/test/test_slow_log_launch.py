"""coop_node (ROS 2) keeps serving its callbacks while its log file cannot be written (a stalled disk).

coop_cbba_robot1.jsonl is a named pipe that the test opens but does not read: once the pipe's buffer (64 KiB) is full,
every write to it blocks, as an append to a busy hard disk can for seconds. The node writes its log from a thread of
its own (LineWriter), so its callbacks, the tick and mu_ never wait for the file: the node still answers a parameter
service call (served by the same two executor threads) while the pipe is full. Then the test reads the pipe: every
state line is there, in order, one per simulated second, as the node wrote them.

If the log were written inside the callbacks (the ROS 1 way), the callback that writes would block while holding mu_,
the other executor thread would block on mu_ in the next tick, and the parameter call would time out.
"""
import json
import os
import select
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import ListParameters
from rosgraph_msgs.msg import Clock

LOG_DIR = tempfile.mkdtemp(prefix='skid_coop_slow_log_')
PIPE = os.path.join(LOG_DIR, 'coop_cbba_robot1.jsonl')
CONFIG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'ros1',
                                      'skid_hardware', 'config', 'coop'))
READER = {}


@pytest.mark.launch_test
def generate_test_description():
    os.mkfifo(PIPE)
    # the read end first (non-blocking), so that the node's open for writing does not wait; it is not read until the
    # end of the test
    READER['fd'] = os.open(PIPE, os.O_RDONLY | os.O_NONBLOCK)
    node = launch_ros.actions.Node(
        package='skid_coop', executable='coop_node', name='coop_node', namespace='robot1', output='screen',
        parameters=[{'robot': 'robot1', 'mates': 'robot2', 'platform': 'scout', 'config_dir': CONFIG,
                     'log_dir': LOG_DIR, 'use_sim_time': True}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {}


def stamp(t):
    return Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


def pipe_bytes():
    """Bytes waiting in the pipe (FIONREAD)."""
    import fcntl
    import struct
    import termios
    return struct.unpack('i', fcntl.ioctl(READER['fd'], termios.FIONREAD, b'\0\0\0\0'))[0]


class SlowLog(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_slow_log')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def test_callbacks_go_on_while_the_log_blocks(self):
        n = self.node
        clock = n.create_publisher(Clock, '/clock', 10)
        odom = n.create_publisher(Odometry, '/robot1/gbplanner/odometry', 20)
        frame = n.create_publisher(TransformStamped, '/robot1/gbplanner/coop/mate_frame', 20)
        params = n.create_client(ListParameters, '/robot1/coop_node/list_parameters')
        deadline = time.time() + 30
        while time.time() < deadline and (odom.get_subscription_count() == 0 or frame.get_subscription_count() == 0
                                          or not params.service_is_ready()):
            self.spin(0.1)
        self.assertTrue(params.service_is_ready())
        t = [100.0]

        def step(seconds):
            end = t[0] + seconds
            while t[0] < end - 1e-9:
                t[0] = round(t[0] + 0.1, 3)
                clock.publish(Clock(clock=stamp(t[0])))
                o = Odometry()
                o.header.stamp, o.header.frame_id = stamp(t[0]), 'robot1/map'
                o.pose.pose.orientation.w = 1.0
                odom.publish(o)
                self.spin(0.005)

        step(1.0)
        f = TransformStamped()  # a teammate frame: the tick then runs to its end and writes the state line each second
        f.header.stamp, f.header.frame_id, f.child_frame_id = stamp(t[0]), 'robot2/map', 'robot1/map'
        f.transform.rotation.w = 1.0
        frame.publish(f)
        # fill the pipe (about 400 bytes a simulated second) until a line no longer fits: a write of up to 4 KiB to a
        # pipe is all or nothing, so the writer then blocks with less than a line of room left
        deadline = time.time() + 180
        while time.time() < deadline and pipe_bytes() < 65536 - 4096:
            step(5.0)
        self.assertGreaterEqual(pipe_bytes(), 65536 - 4096, 'the pipe did not fill')
        step(30.0)  # the log is blocked now; the node goes on
        t_blocked_end = t[0]

        # the executor threads are free: a parameter service call is answered
        fut = params.call_async(ListParameters.Request())
        end = time.time() + 10
        while time.time() < end and not fut.done():
            self.spin(0.05)
        self.assertTrue(fut.done(), 'coop_node does not answer while its log cannot be written')
        self.assertIn('robot', fut.result().result.names)

        # read the pipe out: every state line is there, in order, once per simulated second
        data = b''
        end = time.time() + 30
        while time.time() < end:  # until the node has nothing more to write (the clock stands still now)
            r, _, _ = select.select([READER['fd']], [], [], 1.0)
            if not r:
                break
            chunk = os.read(READER['fd'], 65536)
            if not chunk:
                break
            data += chunk
        text = data.decode()
        text = text[:text.rfind('\n') + 1]  # complete lines only
        lines = [json.loads(line) for line in text.splitlines()]
        self.assertEqual(lines[0]['event'], 'start')
        states = [e['stamp_s'] for e in lines if e['event'] == 'state']
        self.assertGreaterEqual(states[-1], t_blocked_end - 1.0, (states[-5:], t_blocked_end))
        gaps = [round(b - a, 3) for a, b in zip(states, states[1:])]
        # The node writes at its first tick (every 0.2 s) that is 1.0 s after the last line. Where a time cannot be told
        # apart from 1.0 s by rounding (at 128 s and 256 s here), that is one tick later.
        self.assertTrue(all(0.9 <= g <= 1.3 for g in gaps), gaps)
        self.assertLessEqual(sum(g > 1.1 for g in gaps), 3, gaps)


@launch_testing.post_shutdown_test()
class SlowLogExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        try:
            # drain the pipe so that the node's writer can finish at shutdown
            while os.read(READER['fd'], 65536):
                pass
        except (BlockingIOError, OSError):
            pass
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
