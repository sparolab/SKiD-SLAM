"""SKID_ART_MAP_STALE in art_nav_adapter.py: the adapter's tick with a height map that stopped changing while the
robot walks (GY0ilI robot2 after the tbai restart). Needs rospy and nav_msgs to import the adapter; no ROS master.

    python3 -m pytest -p no:cacheprovider exploration/envs/common/ros1/skid_exploration/test/test_art_map_stale.py
"""
import json
import os
import sys
import threading

import numpy as np
import pytest

sys.dont_write_bytecode = True
rospy = pytest.importorskip('rospy')
pytest.importorskip('nav_msgs.msg')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import art_nav_adapter as adapter  # noqa: E402
import art_nav_core as core  # noqa: E402


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


def _set_time(t):
    rospy.rostime._set_rostime(rospy.Time(t))


@pytest.fixture
def sim_time():
    rospy.rostime.set_rostime_initialized(True)
    _set_time(100.0)
    yield
    rospy.rostime.set_rostime_initialized(False)


def _adapter(on):
    a = adapter.Adapter.__new__(adapter.Adapter)
    a.lock, a.nav, a.robot, a.map_frame = threading.RLock(), core.Navigator(core.Config()), 'robot2', 'robot2/map'
    a.pending, a.wake, a.restart_s, a.look_at_goal = None, threading.Event(), 0.0, False
    a.command, a.stuck_cmd, a.following, a.turned, a.nav_fix = None, 0.1, None, None, False
    a.last_look, a.last_stop_path, a.last_state, a.last_status = None, None, None, None
    a.planner_failures, a.planner_restarts, a.reset_pub, a.block_pub = 0, 0, None, None
    a.status_pub, a.path_pub = _Pub(), _Pub()
    a.map_watch = core.MapStaleWatch() if on else None
    a.map_signature = None
    a.events = []
    a.event = lambda name, **fields: a.events.append((name, fields))
    return a


def _tick(a, t, x, z):
    """One tick at sim time t: the robot at (x, 0) facing +x, the map z (raw) just received, goal 5 m ahead."""
    _set_time(t)
    a.pose, a.pose_stamp = (x, 0.0, 0.5, 0.0, 0.0, 0.0), rospy.Time(t)
    grid = core.Grid(z, 0.2, x, 0.0)
    a.grid, a.seen, a.grid_stamp = grid, grid, t
    if a.map_watch is not None:
        a.map_signature = core.map_signature(z)
    a.nav.set_goal(t, (x + 5.0, 0.0, 0.0))
    a.step()
    return json.loads(a.status_pub.sent[-1].data)


@pytest.mark.parametrize('on', [False, True])
def test_frozen_map_while_walking_is_reported_as_map_stale(sim_time, on):
    a = _adapter(on)
    z = np.full((100, 100), np.nan, np.float32)
    z[28:32, 48:52] = 0.0                 # 16 measured cells 3.6 m behind the robot: no known ground ahead
    states = [_tick(a, 100.0 + 0.5 * i, 0.05 * i, z) for i in range(60)]   # 30 s, 1.5 m walked, map unchanged
    last = states[-1]
    assert last['state'] == 'UNREACHABLE'
    if on:
        assert last['reason'] == 'map_stale' and last['map_stale'] is True
        names = [e[0] for e in a.events]
        assert names.count('map_stale') == 1
        stale = dict(a.events)['map_stale']
        assert stale['unchanged_s'] >= 10.0 and stale['measured'] == 16
        # the map changes again: fresh, and no known ground is no_known_ground again
        z2 = z.copy()
        z2[32, 50] = 0.01
        s = _tick(a, 131.0, 3.0, z2)
        assert [e[0] for e in a.events].count('map_fresh') == 1 and s['map_stale'] is False
        s = _tick(a, 131.5, 3.0, z2)
        assert a.nav.reason == 'no_known_ground'
    else:
        assert last['reason'] == 'no_known_ground' and 'map_stale' not in last
        assert not [e for e in a.events if e[0].startswith('map_')]


def test_standing_robot_with_an_unchanged_map_is_not_stale(sim_time):
    a = _adapter(True)
    z = np.full((100, 100), np.nan, np.float32)
    z[28:32, 48:52] = 0.0
    for i in range(60):
        s = _tick(a, 100.0 + 0.5 * i, 0.0, z)
    assert s['reason'] == 'no_known_ground' and s['map_stale'] is False
