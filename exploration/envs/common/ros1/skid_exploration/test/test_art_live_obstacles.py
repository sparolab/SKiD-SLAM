"""SKID_ART_LIVE_OBSTACLES in art_nav_adapter.py: a teammate that stands on ground seen many times is missing in the
averaged height map (run Rws4K9, 662 s) and is taken from the scans themselves. The adapter tests need rospy, nav_msgs and
sensor_msgs to import the adapter; no ROS master.

    python3 -m pytest -p no:cacheprovider envs/common/ros1/skid_exploration/test/test_art_live_obstacles.py
"""
import os
import sys
import threading

import numpy as np
import pytest
import yaml

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import art_nav_core as core  # noqa: E402

HERE = (0.0, 0.0, 0.0)
ART = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'skid_hardware', 'config', 'art')


def box(x, y, length=0.9, width=0.7, height=0.7, step=0.05):
    """Scan points on top of a body at (x, y)."""
    a, b = np.meshgrid(np.arange(-length / 2, length / 2, step), np.arange(-width / 2, width / 2, step))
    return np.stack([x + a.ravel(), y + b.ravel(), np.full(a.size, height)], axis=1)


def flat():
    return core.Grid(np.zeros((100, 100)), 0.2, 0.0, 0.0)


def places(points, grid=None, pose=HERE):
    live = core.LiveObstacles()
    live.add(0.0, points, pose)
    return live.update(0.0, grid or flat())


def test_a_teammate_the_map_does_not_show_is_closed():
    cells = places(box(2.0, 0.0))
    assert len(cells) and (np.abs(cells - (2.0, 0.0)) < (0.6, 0.5)).all()
    grid = flat()
    layer, closed = core.slope_traversability(grid, 0.0, robot=HERE, blocks=[(x, y, 0.4) for x, y in cells.tolist()])
    assert closed > len(cells) and layer[grid.index(2.0, 0.0)] == 0.0 and layer[grid.index(2.0, 2.0)] == 1.0


@pytest.mark.parametrize('points', [
    box(2.0, 0.0, height=0.1),                               # the ground
    box(2.0, 0.0, height=3.5),                               # a ceiling
    box(0.0, 0.0, 0.8, 0.5),                                 # the robot itself
    box(7.0, 0.0),                                           # out of reach
    box(2.0, 0.0)[:4],                                       # a few stray points
])
def test_no_obstacle(points):
    assert len(places(points)) == 0


def test_a_wall_the_map_has_is_left_to_art():
    grid = flat()
    grid.z[grid.index(2.0, 0.0)[0]:, :] = 0.7
    assert len(places(box(2.1, 0.0, length=0.1, height=1.0), grid)) == 0


def test_what_stood_still_is_kept_out_of_view_and_ends_when_its_ground_is_seen():
    live, grid = core.LiveObstacles(), flat()
    for t in np.arange(0.0, 6.1, 0.5):
        live.add(t, box(2.0, 0.0), HERE)
        assert len(live.update(t, grid))
    assert len(live.update(14.0, grid))                      # the robot looks elsewhere
    assert len(live.update(16.5, grid)) == 0                 # hold_s
    for t in np.arange(20.0, 26.1, 0.5):
        live.add(t, box(2.0, 0.0), HERE)
        live.update(t, grid)
    live.add(28.0, box(2.0, 0.0, 1.4, 1.2, height=0.0), HERE)
    assert len(live.update(28.0, grid)) == 0                 # it has gone


@pytest.mark.parametrize('speed', [0.3, 0.5])
def test_a_teammate_that_walks_past_leaves_no_trail(speed):
    live, grid = core.LiveObstacles(), flat()
    for t in np.arange(0.0, 8.0, 0.2):
        live.add(t, box(2.0, -2.0 + speed * t, 0.7, 0.9), HERE)
        cells = live.update(t, grid)
        assert np.ptp(cells[:, 1]) < 0.9 + 0.4 + 1.2 * speed * live.window + 0.2     # its body and the way of window_s
    assert len(live.update(9.5, grid)) == 0                  # out of view


def test_an_object_that_stood_is_kept_whole_after_a_short_look():
    """Rws4K9, 636 to 640 s: robot1 stood there and was in view for 4 s; a corner of it only at the end."""
    live, grid = core.LiveObstacles(), flat()
    for t in np.arange(0.0, 3.6, 0.5):
        live.add(t, box(2.0, 0.0), HERE)
        if t > 3.0:
            live.add(t, box(2.5, 0.4, 0.3, 0.3), HERE)
        whole = live.update(t, grid)
    assert len(live.update(10.0, grid)) == len(whole)


def test_the_places_stay_where_they_are_while_the_map_moves_with_the_robot():
    live, body = core.LiveObstacles(), box(2.013, 0.011)     # no point on the edge of a cell
    live.add(0.0, body, HERE)
    before = sorted(map(tuple, live.update(0.0, flat()).round(3)))
    live.add(2.0, body, HERE)                                # after window_s: this scan alone
    after = sorted(map(tuple, live.update(2.0, core.Grid(np.zeros((100, 100)), 0.2, 0.6, -0.4)).round(3)))
    assert before == after


def test_a_place_that_stopped_the_robot_is_closed_for_a_while():
    nav = core.Navigator(core.Config())
    nav.close_live(10.0, (1.2, 0.0), 0.4, 10.0)
    nav.close_live(12.0, (1.25, 0.0), 0.4, 10.0)             # the same place: one entry, held longer
    assert nav.open_blocks(21.0) == [(1.25, 0.0, 0.4)] and nav.open_blocks(22.5) == []


@pytest.mark.parametrize('at, path, blocked', [
    ((1.4, 0.0), [(0.0, 0.0), (4.0, 0.0)], True),           # in the way over the next metre
    ((3.0, 0.0), [(0.0, 0.0), (4.0, 0.0)], False),          # farther: ART plans round it
    ((1.4, 1.2), [(0.0, 0.0), (4.0, 0.0)], False),          # beside the way
    ((1.4, 0.0), [(0.0, 0.0), (0.0, 3.0)], False),          # the way leads elsewhere
    ((0.9, 0.0), [(0.0, 0.0), (-3.0, 0.0)], False),         # close in front, the robot leaves backwards
])
def test_way_blocked(at, path, blocked):
    found = core.way_blocked(path, HERE, places(box(*at)), 1.0, 0.6, 0.35)
    assert (found is not None) == blocked


def own_boxes(platform):
    """The boxes of this check in a platform's own file."""
    values = yaml.safe_load(open(os.path.join(ART, platform, 'adapter.yaml')))
    return {k[len('live_'):]: v for k, v in values.items() if k.startswith('live_')}


def test_the_go2_sees_what_stands_close_ahead_of_it():
    """The Go2 with its legs is 0.70 x 0.31 m. A post 0.45 m ahead of its centre, 0.10 m before its nose, lies inside the ANYmal's box and would
    be left out of the scans as the robot itself, as the wall was in run 17OF6Y at 477 s."""
    itself, post = box(0.0, 0.0, 0.70, 0.31, height=0.35, step=0.02), box(0.5, 0.0, 0.1, 0.6, step=0.02)
    for boxes, seen in ((own_boxes('hercules_go2'), True), ({}, False)):
        live = core.LiveObstacles(**boxes)
        live.add(0.0, itself, HERE)
        assert len(live.update(0.0, flat())) == 0            # its own points are no obstacle
        live.add(0.1, post, HERE)
        found = core.way_blocked([(0.0, 0.0), (4.0, 0.0)], HERE, live.update(0.1, flat()), 1.0, live.half_length, live.half_width)
        assert (found is not None) is seen


def test_the_go2_keeps_its_body_and_the_corner_of_a_cell_clear():
    b = own_boxes('hercules_go2')
    assert 0.35 <= b['own_half_length'] <= 0.37 and 0.155 <= b['own_half_width'] <= 0.175
    corner = 0.2 * np.sqrt(0.5)                              # from the centre of a 0.2 m cell, which is what way_blocked compares
    assert b['half_length'] >= 0.35 + corner + 0.05 and b['half_width'] >= 0.155 + corner + 0.05


def test_drop_path_stands_and_asks_again():
    nav = core.Navigator(core.Config())
    nav.set_goal(0.0, (5.0, 0.0, 0.0))
    request = dict(t=0.0, goal_id=nav.goal_id, goal=nav.goal, target=(5.0, 0.0), back=0.0, clipped=False, timed_out=False)
    assert nav.result(0.1, request, True, [(0.0, 0.0), (5.0, 0.0)], 'ok')
    assert nav.may_follow(0.2, (0.0, 0.0))
    nav.next_plan = 9.0
    nav.drop_path(0.2, 'obstacle')
    assert not nav.may_follow(0.2, (0.0, 0.0)) and nav.next_plan == pytest.approx(0.5) and nav.reason == 'obstacle'


# ------------------------------------------------------------------------------------------- the adapter
rospy = pytest.importorskip('rospy')
pytest.importorskip('nav_msgs.msg')
pc2 = pytest.importorskip('sensor_msgs.point_cloud2')
from sensor_msgs.msg import PointField  # noqa: E402
from std_msgs.msg import Header  # noqa: E402
import art_nav_adapter as adapter  # noqa: E402

WAY = [(0.0, 0.0), (4.0, 0.0)]


@pytest.fixture
def sim_time():
    rospy.rostime.set_rostime_initialized(True)
    rospy.rostime._set_rostime(rospy.Time(100.0))
    yield
    rospy.rostime.set_rostime_initialized(False)


def cloud(points, frame='robot2/map'):
    fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    return pc2.create_cloud(Header(frame_id=frame), fields, np.c_[points, np.zeros(len(points))])


def _adapter(live):
    a = adapter.Adapter.__new__(adapter.Adapter)
    a.lock, a.map_frame, a.pose, a.live, a.live_ahead = threading.RLock(), 'robot2/map', (0.0,) * 6, live, 1.0
    return a


def test_adapter_reads_the_scan(sim_time):
    a = _adapter(core.LiveObstacles())
    a.on_scan(cloud(box(1.4, 0.0), frame='map'))             # a frame it does not know
    assert a.live.scans == []
    a.on_scan(cloud(box(1.4, 0.0)))
    a.live.update(100.0, flat())
    x, y = a.live_block(WAY, a.pose)
    assert abs(x - 1.2) < 0.4 and abs(y) < 0.2


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, message):
        self.sent.append(message)


def _maps(live, *scans):
    """The maps that go to ART, one a second: the heights are flat every time, scans are what the LiDAR shows in each second."""
    a = _adapter(live)
    a.nav, a.map_watch, a.map_pub, a.event = core.Navigator(core.Config()), None, _Pub(), lambda name, **fields: None
    a.sensor_height, a.hole_cells, a.footprint, a.max_slope, a.slope_span = 0.0, 2, 4.0, 0.0, 0.4
    a.open_ahead, a.open_side, a.live_close = 0.7, 0.65, 0.4
    grid = flat()
    message = adapter.GridMap()
    message.info.header.frame_id, message.info.resolution, message.layers = a.map_frame, grid.res, ['elevation']
    data = adapter.Float32MultiArray()
    data.layout.dim = [adapter.MultiArrayDimension('column_index', grid.ny, grid.nx * grid.ny),
                       adapter.MultiArrayDimension('row_index', grid.nx, grid.nx)]
    data.data = core.array_to_layer(grid.z)
    message.data = [data]
    for k, points in enumerate(scans):
        rospy.rostime._set_rostime(rospy.Time(100.0 + 2.0 * k))
        if live is not None:
            live.scans = [(rospy.get_time(), points)]
        a.convert(message)
    return a.map_pub.sent


def _waiting(maps):
    """What ART holds when all these maps come between two of its calls (PlannerRos::mapCallback with GridMapRosConverter::fromMessage):
    each goes into the one that waits, whose layers are emptied (NaN) first but stay."""
    held = {}
    for one in maps:
        held = {name: np.full(100 * 100, np.nan) for name in held}
        held.update({name: np.array(data.data) for name, data in zip(one.layers, one.data)})
    return held


def test_the_map_after_the_last_closed_cell_is_open_for_art(sim_time):
    ground = box(2.0, 0.0, 1.5, 1.3, height=0.0)
    maps = _maps(core.LiveObstacles(), ground, box(2.0, 0.0), ground)
    assert [one.layers for one in maps] == [['elevation', 'traversability']] * 3
    closed = [int((np.array(one.data[1].data) < 0.5).sum()) for one in maps]
    assert closed[0] == 0 and closed[1] > 20 and closed[2] == 0
    for k in range(1, 4):                                    # one, two or three maps wait for ART's next call
        assert (_waiting(maps[-k:])['traversability'] == 1.0).all()


def test_switched_off_art_gets_the_heights_alone(sim_time):
    assert [one.layers for one in _maps(None, None, None)] == [['elevation']] * 2


def test_switched_off_nothing_is_checked():
    assert adapter.Adapter.live is None and _adapter(None).live_block(WAY, (0.0,) * 6) is None
