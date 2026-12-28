"""coop_node.launch.py starts coop_node from an install space (ROS 2).

The launch file itself is included, as `ros2 launch skid_coop coop_node.launch.py robot:=... start:=true` does, for a
wheeled robot, a walking robot and a drone. Nothing here gives the node a config_dir: it is the launch file's, in the
installed skid_hardware. Each node must write its start line and stay alive.

Before, the launch file gave share/skid_hardware/config/coop, where the files that config/coop/anymal_c.yaml names by
relative paths (skid_exploration's robot.launch, patches/art_planner.patch) do not exist: every platform reads
anymal_c.yaml for the terrain plane, so every node ended with "coop: cannot open ...". The other launch tests of this
package give the node the ROS 1 source folder and did not see it.
"""
import json
import os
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


@launch_testing.post_shutdown_test()
class CoopLaunchFileExit(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, (0, -2, -15), info.process_name)
