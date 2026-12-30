"""Which unseen cells gbplanner_travel_fill.py gives to CUTE as free ground: the circle at the start, afterwards only
where the body has stood. Needs rospy to import the node; no ROS master.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/planner/test_gbplanner_travel_fill.py
"""
import math
import os
import re
import sys

import numpy as np
import pytest

sys.dont_write_bytecode = True
rospy = pytest.importorskip('rospy')
grid_map = pytest.importorskip('grid_map_msgs.msg')
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import Float32MultiArray, MultiArrayDimension  # noqa: E402
import gbplanner_travel_fill as fill  # noqa: E402

RES, N = 0.2, 100
HERE = os.path.dirname(os.path.abspath(__file__))
HARDWARE = os.path.join(HERE, '..', '..', '..', 'skid_hardware', 'config')
SCOUT = {'~localPlanner/vehicleLength': 0.925, '~localPlanner/vehicleWidth': 0.700, '~odometry_topic': 'odom'}
ANYMAL = {'~localPlanner/vehicleLength': 1.30, '~localPlanner/vehicleWidth': 0.90, '~odometry_topic': 'odom',
          '~travel_fill_radius_m': 1.8, '~sensor_offset_x': 0.25}


class _Pub:
    def __init__(self, *args, **kwargs):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


@pytest.fixture
def node(monkeypatch):
    def make(params=SCOUT):
        def get(name, *default):
            if name in params:
                return params[name]
            if default:
                return default[0]
            raise KeyError(name)
        monkeypatch.setattr(fill.rospy, 'get_param', get)
        monkeypatch.setattr(fill.rospy, 'Publisher', _Pub)
        monkeypatch.setattr(fill.rospy, 'Subscriber', lambda *args, **kwargs: None)
        return fill.TravelFill()
    return make


def at(node, x, y=0.0, yaw=0.0):
    """One odometry message (the LiDAR's pose)."""
    msg = Odometry()
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    node.on_odom(msg)


def drive(node, x0, x1, step=0.05):
    for x in np.arange(x0, x1 + 1e-9, step):
        at(node, float(x))


def filled(node, seen=None, centre=(0.0, 0.0), start=(0, 0)):
    """The cells (x, y of their middles) that come out free of a map in which only the cells `seen` (cost 0.7) are measured."""
    x = centre[0] + N * RES / 2 - (np.arange(N) + 0.5) * RES
    y = centre[1] + N * RES / 2 - (np.arange(N) + 0.5) * RES
    cost = np.full((N, N), np.nan, np.float32)
    if seen is not None:
        cost[seen(x[:, None], y[None, :])] = 0.7
    stored = np.roll(cost, start, axis=(0, 1))        # a circular buffer that begins at `start`
    msg = grid_map.GridMap(layers=['traversability'])
    msg.info.resolution, msg.info.length_x, msg.info.length_y = RES, N * RES, N * RES
    msg.info.pose.position.x, msg.info.pose.position.y = centre
    msg.outer_start_index, msg.inner_start_index = start
    layer = Float32MultiArray(data=stored.T.reshape(-1).tolist())
    layer.layout.dim = [MultiArrayDimension('column_index', N, N * N), MultiArrayDimension('row_index', N, N)]
    msg.data = [layer]
    node.on_map(msg)
    out = np.roll(np.array(node.pub.sent[-1].data[0].data, np.float32).reshape(N, N).T, (-start[0], -start[1]), axis=(0, 1))
    if seen is not None:
        assert (out[np.isfinite(cost)] == np.float32(0.7)).all()          # what was measured is never changed
    r, c = np.nonzero(out == 0.0)
    return {(round(float(x[i]), 2), round(float(y[k]), 2)) for i, k in zip(r, c)}


def circle(radius, cx=0.0, cy=0.0):
    middles = np.arange(-N * RES / 2 + RES / 2, N * RES / 2, RES)
    return {(round(float(a), 2), round(float(b), 2)) for a in middles for b in middles if math.hypot(a - cx, b - cy) < radius}


def test_a_robot_that_has_not_moved_gets_the_whole_circle(node):
    n = node()
    at(n, 0.0)
    assert filled(n) == circle(1.5)


def test_noise_while_standing_and_a_turn_on_the_spot_do_not_end_the_start(node):
    for params, radius in ((SCOUT, 1.5), (ANYMAL, 1.8)):      # the ANYmal's LiDAR goes round the body's middle in the turn
        n = node(params)
        rng = np.random.RandomState(1)
        off = params.get('~sensor_offset_x', 0.0)
        for k in range(2000):
            yaw = 2 * math.pi * k / 500.0
            at(n, off * math.cos(yaw) + rng.uniform(-0.02, 0.02), off * math.sin(yaw) + rng.uniform(-0.02, 0.02), yaw)
        assert n.driven == 0.0
        assert filled(n) >= circle(radius - 0.05, off, 0.0)


def test_the_circle_ends_after_two_metres_of_driving(node):
    n = node()
    drive(n, 0.0, 1.95)
    assert (3.1, 0.1) in filled(n)                            # 1.15 m ahead of the middle, never stood on
    drive(n, 2.0, 2.2)
    cells = filled(n)
    assert (3.1, 0.1) not in cells and (2.1, 0.9) not in cells
    assert (0.1, 0.1) in cells and (2.1, 0.1) in cells        # under the body, now and before
    assert all(-0.52 <= x <= 2.72 and abs(y) <= 0.41 for x, y in cells)


def test_a_way_there_and_back_counts_as_driven(node):
    n = node()
    for _ in range(4):
        drive(n, 0.0, 0.5)
        for x in np.arange(0.5, -1e-9, -0.05):
            at(n, float(x))
    assert n.driven >= 2.0 and (1.3, 0.1) not in filled(n)


def test_an_unseen_ditch_ahead_stays_blocked_after_the_start(node):
    """The Scout's fall: flat ground is measured up to an edge 0.65 m ahead, what lies behind the edge was never seen."""
    n = node()
    drive(n, -5.0, 0.0)
    assert not {c for c in filled(n, seen=lambda x, y: (x < 0.65) & (np.abs(y) < 9)) if c[0] > 0.65}
    fresh = node()
    at(fresh, 0.0)
    assert {c for c in filled(fresh, seen=lambda x, y: (x < 0.65) & (np.abs(y) < 9)) if c[0] > 0.65}   # at the start it is filled


def test_the_body_turns_with_the_robot(node):
    n = node()
    drive(n, -5.0, 0.0)
    n.stood.clear()
    at(n, 0.0, 0.0, math.pi / 2)
    cells = filled(n)
    assert (0.1, 0.3) in cells and (0.1, -0.3) in cells and (0.5, 0.1) not in cells


def test_one_pose_leaves_no_hole_under_a_turned_body(node):
    """After a jump of the odometry the robot has one pose only."""
    res, rng = fill.STOOD_RES_M, np.random.RandomState(2)
    poses = [(0.0, 0.0, math.radians(30))] + [tuple(rng.uniform(-3, 3, 3)) for _ in range(100)]
    for x, y, yaw in poses:
        n = node()
        at(n, x, y, yaw)
        expected = set()
        for i in range(int(math.floor((x - 1) / res)), int(math.floor((x + 1) / res)) + 1):
            for j in range(int(math.floor((y - 1) / res)), int(math.floor((y + 1) / res)) + 1):
                dx, dy = (i + 0.5) * res - x, (j + 0.5) * res - y
                if abs(math.cos(yaw) * dx + math.sin(yaw) * dy) <= 0.4625 and abs(math.cos(yaw) * dy - math.sin(yaw) * dx) <= 0.35:
                    expected.add((i, j))
        assert n.stood == expected and 230 < len(expected) < 290          # 0.925 x 0.70 m are 259 cells


def test_the_lidar_ahead_of_the_middle_is_taken_into_account(node):
    n = node(ANYMAL)
    drive(n, -5.0, 0.25)                                      # the body's middle ends at 0
    cells = filled(n)
    assert max(x for x, _ in cells) == 0.5 or max(x for x, _ in cells) == 0.7
    assert max(abs(y) for _, y in cells) <= 0.5


def test_a_jump_of_the_odometry_is_no_way_and_forgets_the_old_ground(node):
    n = node()
    at(n, 0.0)
    at(n, 5.0)
    assert n.driven == 0.0 and filled(n) >= circle(1.45, 5.0, 0.0)   # still the start
    m = node()
    drive(m, 0.0, 3.0)
    at(m, 6.0)
    cells = filled(m)
    assert m.driven >= 2.0 and (6.1, 0.1) in cells and (3.1, 0.1) not in cells and (7.1, 0.1) not in cells


def test_a_node_started_anew_begins_with_the_circle_again(node):
    old = node()
    drive(old, 0.0, 3.0)
    new = node()
    at(new, 3.0)
    assert (4.1, 0.1) not in filled(old) and (4.1, 0.1) in filled(new)


def test_bad_odometry_is_left_out(node):
    n = node()
    at(n, 0.0)
    at(n, float('nan'))
    assert filled(n) == circle(1.5)


def test_a_circular_buffer_gives_the_same_cells(node):
    n = node()
    drive(n, 0.0, 3.0)
    assert filled(n, start=(37, 81)) == filled(n) and filled(n)
    assert filled(n, centre=(2.0, -1.0), start=(5, 0)) == filled(n)


def test_every_folder_of_cute_has_the_settings_and_a_body_size():
    folders = [f for f in os.listdir(os.path.join(HARDWARE, 'gbplanner'))      # the Go2's folder has only ART's height map
               if os.path.isfile(os.path.join(HARDWARE, 'gbplanner', f, 'cute', 'skid_bridge.yaml'))]
    assert sorted(folders) == ['anymal_c', 'hercules_husky', 'husky', 'scout']
    for f in folders:
        with open(os.path.join(HARDWARE, 'gbplanner', f, 'cute', 'skid_bridge.yaml')) as g:
            assert re.search(r'^travel_fill_start_m: 2\.0\b', g.read(), re.M), f
        with open(os.path.join(HARDWARE, 'navigation', f + '.yaml')) as g:
            text = g.read()
        assert text.count('localPlanner:') == 1 and 'vehicleLength:' in text and 'vehicleWidth:' in text, f
