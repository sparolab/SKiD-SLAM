"""coop_node.launch.py starts coop_node from an install space (ROS 2).

The launch file itself is included, as `ros2 launch skid_coop coop_node.launch.py robot:=... start:=true` does, for a
wheeled robot, a walking robot and a drone. Nothing here gives the node a config_dir: it is the launch file's, in the
installed skid_hardware. Each node must write its start line and stay alive.

SKID_COOP_REGION_FENCE=on (campus.env and city.env have it): `ros2 launch` without the scene's fence file or without the
robot's start pose is refused and starts no node; with them the node's start line has the fence.

Before, the launch file gave share/skid_hardware/config/coop, where the files that config/coop/anymal_c.yaml names by
relative paths (skid_exploration's robot.launch, patches/art_planner.patch) do not exist: every platform reads
anymal_c.yaml for the terrain plane, so every node ended with "coop: cannot open ...". The other launch tests of this
package give the node the ROS 1 source folder and did not see it.
"""
import json
import os
import signal
import subprocess
import tempfile
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.events.process import ProcessExited
from launch.launch_description_sources import PythonLaunchDescriptionSource

LOG_DIR = tempfile.mkdtemp(prefix='skid_coop_launch_file_')
ROBOTS = {'robot1': 'scout', 'robot2': 'anymal_c', 'robot3': 'drone'}


@pytest.mark.launch_test
def generate_test_description():
    path = os.path.join(get_package_share_directory('skid_coop'), 'launch', 'coop_node.launch.py')
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={
            'robot': robot, 'index': robot[-1], 'platform': platform, 'log_dir': LOG_DIR, 'start': 'true',
            'mates': ','.join(r for r in ROBOTS if r != robot)}.items())
        for robot, platform in ROBOTS.items()] + [launch_testing.actions.ReadyToTest()])


def start_lines(robot):
    path = os.path.join(LOG_DIR, 'coop_cbba_%s.jsonl' % robot)
    if not os.path.isfile(path):
        return []
    out = []
    with open(path) as f:
        for line in f:
            if line.endswith('\n') and line.strip():
                e = json.loads(line)
                if e['event'] == 'start':
                    out.append(e)
    return out


class CoopLaunchFileTest(unittest.TestCase):
    def test_nodes_start(self, proc_info, proc_output):
        end = time.time() + 60.0
        while time.time() < end and not all(start_lines(r) for r in ROBOTS):
            time.sleep(0.2)
        for robot, platform in ROBOTS.items():
            lines = start_lines(robot)
            self.assertEqual(len(lines), 1, '%s (%s) wrote no start line' % (robot, platform))
            self.assertEqual(lines[0]['data']['platform'], platform)
        time.sleep(2.0)
        names = proc_info.process_names()
        self.assertEqual(len(names), 3, names)
        for name in names:   # still running: no node has ended after its start line
            self.assertNotIsInstance(proc_info[name], ProcessExited, name)


class RegionFenceThroughTheLaunchFile(unittest.TestCase):
    """SKID_COOP_REGION_FENCE=on with `ros2 launch`, as a profile of campus or city gives it."""
    FENCE = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'envs', 'gazebo', 'ros1',
                                         'config', 'scene_fence.yaml'))

    def launch(self, robot, log_dir, extra_env, *arguments):
        env = {k: v for k, v in os.environ.items() if not k.startswith('SKID_R1_')}
        # the scene's fence is on too, as ROS 1's run script asks with the region fence (and campus.env has it)
        env.update(SKID_COOP_REGION_FENCE='on', SKID_SCENE_FENCE='on')
        env.update(extra_env)
        return subprocess.Popen(['ros2', 'launch', 'skid_coop', 'coop_node.launch.py', 'robot:=' + robot, 'index:=1',
                                 'start:=true', 'log_dir:=' + log_dir] + list(arguments), env=env, text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)

    def test_refused_without_the_fence(self):
        # no fence_file: ROS 1 would have loaded the scene's fence, so no node may start without one
        log_dir = tempfile.mkdtemp(prefix='skid_coop_fence_none_')
        p = self.launch('robot7', log_dir, {})
        out, _ = p.communicate(timeout=60)
        self.assertNotEqual(p.returncode, 0, out)
        self.assertIn('SKID_COOP_REGION_FENCE=on needs fence_file', out)
        self.assertEqual(os.listdir(log_dir), [], 'a node was started')
        # the file but no start pose
        p = self.launch('robot7', log_dir, {}, 'fence_file:=' + self.FENCE)
        out, _ = p.communicate(timeout=60)
        self.assertNotEqual(p.returncode, 0, out)
        self.assertIn('start pose', out)
        self.assertEqual(os.listdir(log_dir), [], 'a node was started')

    def test_refused_values(self):
        # a value ROS 1's run script refuses must not start a node: above all not a node without the fence
        spawn = 'fence_spawn:=-150 -100 0.3'
        for env, sentence in (
                ({'SKID_COOP_REGION_FENCE': 'true'}, 'SKID_COOP_REGION_FENCE must be on or off.'),
                ({'SKID_COOP_REGION_FENCE': 'ON'}, 'SKID_COOP_REGION_FENCE must be on or off.'),
                ({'SKID_SCENE_FENCE': 'off'}, 'SKID_COOP_REGION_FENCE=on needs SKID_SCENE_FENCE=on'),
                ({'SKID_COOP_KEEP': '1'}, 'SKID_COOP_KEEP must be on or off.'),
                ({'SKID_MEET': 'on'}, 'SKID_MEET must be off, periodic or opportunistic.')):
            log_dir = tempfile.mkdtemp(prefix='skid_coop_refused_')
            p = self.launch('robot6', log_dir, env, 'fence_file:=' + self.FENCE, spawn)
            try:
                out, _ = p.communicate(timeout=60)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                out, _ = p.communicate()
                self.fail('%s: the launch went on:\n%s' % (env, out))
            self.assertNotEqual(p.returncode, 0, out)
            self.assertIn(sentence, out)
            self.assertEqual(os.listdir(log_dir), [], '%s: a node was started' % env)

    def test_fence_reaches_the_node(self):
        import yaml
        with open(self.FENCE) as f:
            points = len(yaml.safe_load(f)['fence_area'])
        for robot, env, arguments in (
                ('robot8', {}, ['fence_spawn:=-150 -100 0.3']),
                ('robot9', {'SKID_R1_X': '-150', 'SKID_R1_Y': '-100', 'SKID_R1_YAW': '0.3'}, [])):
            log_dir = tempfile.mkdtemp(prefix='skid_coop_fence_%s_' % robot)
            p = self.launch(robot, log_dir, env, 'fence_file:=' + self.FENCE, *arguments)
            try:
                path = os.path.join(log_dir, 'coop_cbba_%s.jsonl' % robot)
                end = time.time() + 60.0
                line = ''
                while time.time() < end and p.poll() is None and not line.endswith('\n'):
                    time.sleep(0.2)
                    if os.path.isfile(path):
                        with open(path) as f:
                            line = f.readline()
                self.assertTrue(line.endswith('\n'), '%s wrote no start line' % robot)
                start = json.loads(line)
                self.assertEqual(start['event'], 'start')
                self.assertEqual(start['data'].get('region_fence_points'), points, robot)
            finally:
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGINT)
                try:
                    p.communicate(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.communicate()

    def test_points_with_a_height(self):
        # four points x, y, z: the node gets four points with their x and y (ROS 1 reads area[i][0], area[i][1]),
        # not six made of all twelve numbers
        import re
        log_dir = tempfile.mkdtemp(prefix='skid_coop_fence_xyz_')
        fence = os.path.join(log_dir, 'fence.yaml')
        with open(fence, 'w') as f:
            f.write('fence_area: [[-50, -40, 7], [60, -30, 7], [70, 80, 7], [-20, 90, 7]]\n')
        p = self.launch('robot6', log_dir, {}, 'fence_file:=' + fence, 'fence_spawn:=0 0 0')
        out = ''
        try:
            path = os.path.join(log_dir, 'coop_cbba_robot6.jsonl')
            end = time.time() + 60.0
            line = ''
            while time.time() < end and p.poll() is None and not line.endswith('\n'):
                time.sleep(0.2)
                if os.path.isfile(path):
                    with open(path) as f:
                        line = f.readline()
            self.assertTrue(line.endswith('\n'), 'no start line')
            self.assertEqual(json.loads(line)['data'].get('region_fence_points'), 4)
        finally:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
            try:
                out, _ = p.communicate(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                out, _ = p.communicate()
        printed = [l for l in out.splitlines() if 'region fence in this robot' in l]
        self.assertEqual(len(printed), 1, out)
        points = [(float(a), float(b)) for a, b in re.findall(r'\((-?[0-9.]+), (-?[0-9.]+)\)', printed[0])]
        self.assertEqual(points, [(-50.0, -40.0), (60.0, -30.0), (70.0, 80.0), (-20.0, 90.0)])


@launch_testing.post_shutdown_test()
class CoopLaunchFileExit(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, (0, -2, -15), info.process_name)
