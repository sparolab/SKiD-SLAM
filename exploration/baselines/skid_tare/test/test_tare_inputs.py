"""tare_inputs.py without a ROS master: the fence polygon in the robot's own frame is what scene_fence.py computes, in
the order of the scene file, and the scan's pose is the identity with the cloud's header.

    python3 -m pytest -p no:cacheprovider exploration/baselines/skid_tare/test/test_tare_inputs.py
"""
import importlib.util
import math
import os
import sys

import yaml
from std_msgs.msg import Header

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
EXPLORATION = os.path.join(HERE, '..', '..', '..')


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


T = load('tare_inputs', os.path.join(HERE, '..', 'scripts', 'tare_inputs.py'))
F = load('scene_fence', os.path.join(EXPLORATION, 'ros1', 'skid_exploration', 'scripts', 'scene_fence.py'))
KEEP_IN = [(float(x), float(y)) for x, y in
           yaml.safe_load(open(os.path.join(EXPLORATION, 'envs', 'gazebo', 'ros1', 'config', 'scene_fence.yaml')))['keep_in']]


def test_boundary_is_the_scene_polygon_in_the_own_frame():
    spawn = (-20.0, -27.0, 3.052871)
    msg = T.boundary(KEEP_IN, spawn, 'robot2/map', None)
    assert msg.header.frame_id == 'robot2/map'
    assert len(msg.polygon.points) == len(KEEP_IN) >= 3
    for point, corner in zip(msg.polygon.points, KEEP_IN):
        x, y = F.world_to_own(corner, spawn)
        assert abs(point.x - x) < 1e-4 and abs(point.y - y) < 1e-4 and point.z == 0.0


def test_the_spawn_point_is_the_origin_and_the_heading_the_x_axis():
    spawn = (5.0, -3.0, math.pi / 2)
    msg = T.boundary([(5.0, -3.0), (5.0, -1.0), (4.0, -3.0)], spawn, 'robot1/map', None)
    got = [(round(p.x, 6), round(p.y, 6)) for p in msg.polygon.points]
    assert got == [(0.0, 0.0), (2.0, 0.0), (0.0, 1.0)]


def test_the_own_position_is_inside_the_polygon_at_the_start():
    for spawn in ((-20.0, -27.0, 3.05), (-17.0, -22.0, 0.0)):
        own = [F.world_to_own(c, spawn) for c in KEEP_IN]
        assert F.inside(own, (0.0, 0.0))


def test_scan_pose_is_the_identity_with_the_clouds_header():
    header = Header(frame_id='robot1/map')
    header.stamp.secs, header.stamp.nsecs = 12, 500
    msg = T.identity(header)
    assert (msg.header.frame_id, msg.child_frame_id) == ('robot1/map', 'robot1/map')
    assert (msg.header.stamp.secs, msg.header.stamp.nsecs) == (12, 500)
    t, q = msg.transform.translation, msg.transform.rotation
    assert (t.x, t.y, t.z, q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
