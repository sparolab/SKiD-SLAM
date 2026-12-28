"""The way back of gbplanner_robot_bridge.py for ground robots without ART navigation (SKID_GB_WAY_BACK, bridge
parameter way_back_robots: all (default) or art, the behaviour before). Needs rospy to import the bridge; no ROS
master.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/test_gbplanner_bridge_way_back.py
"""
import os
import sys
import threading

import pytest

sys.dont_write_bytecode = True
rospy = pytest.importorskip('rospy')
pytest.importorskip('trajectory_msgs')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import gbplanner_robot_bridge as bridge  # noqa: E402


def test_way_back_applies_with_art_always_and_without_it_only_with_all():
    assert bridge.way_back_applies(True, 'all') and bridge.way_back_applies(True, 'art')
    assert bridge.way_back_applies(False, 'all')
    assert not bridge.way_back_applies(False, 'art')


class _Pub:
    def __init__(self, *args, **kwargs):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


def _bridge(monkeypatch, params):
    """The real constructor with the ROS connections replaced: only the parameters count."""
    values = dict({'~robot': 'robot1'}, **params)
    monkeypatch.setattr(bridge.rospy, 'get_param', lambda name, default=None: values.get(name, default))
    for name in ('Publisher', 'ServiceProxy'):
        monkeypatch.setattr(bridge.rospy, name, _Pub)
    monkeypatch.setattr(bridge.rospy, 'Subscriber', lambda *args, **kwargs: None)
    monkeypatch.setattr(bridge.rospy, 'Timer', lambda *args, **kwargs: None)
    return bridge.Bridge()


def test_parameter_turns_the_way_back_on_without_art_and_leaves_art_and_the_trap_as_they_were(monkeypatch):
    assert _bridge(monkeypatch, {}).way_back.back_m == 3.0                                   # default all
    assert _bridge(monkeypatch, {'~way_back_robots': 'all', '~way_back_m': 2.0}).way_back.back_m == 2.0
    assert _bridge(monkeypatch, {'~way_back_robots': 'art'}).way_back.back_m == 0.0          # as before
    for robots in ('all', 'art'):
        b = _bridge(monkeypatch, {'~way_back_robots': robots, '~art_navigation': True})
        assert b.way_back.back_m == 3.0 and b.trap.failures == 3
    b = _bridge(monkeypatch, {})
    assert b.trap.failures == 0 and not b.report and not b.report_refused   # the rest stays ART-only
    with pytest.raises(ValueError):
        _bridge(monkeypatch, {'~way_back_robots': 'none'})


def _stepping_bridge(monkeypatch, robots):
    b = _bridge(monkeypatch, {'~way_back_robots': robots})
    b.events, b.calls = [], []
    b.event = lambda name, **fields: b.events.append((name, fields))
    b.call = lambda proxy, name: b.calls.append(name) or True
    b.started, b.released, b.first_odom = True, True, rospy.Time(0.0)
    now = rospy.Time(0.0)
    monkeypatch.setattr(bridge.rospy.Time, 'now', staticmethod(lambda: now))
    return b


def _step(monkeypatch, b, t, pose):
    now = rospy.Time(t)
    monkeypatch.setattr(bridge.rospy.Time, 'now', staticmethod(lambda: now))
    b.pose, b.pose_stamp = pose, now
    b.step()


def _path(b, points, t):
    """What on_trajectory leaves behind (it needs a message): the path, its arc length, a new path_seq."""
    b.path, b.idx = points, 0
    b.cum = [0.0]
    for a, c in zip(points[:-1], points[1:]):
        b.cum.append(b.cum[-1] + ((c[0] - a[0]) ** 2 + (c[1] - a[1]) ** 2) ** 0.5)
    b.path_seq += 1
    b.last_activity = rospy.Time(t)
    b.way_back.path_arrived(b.cum[-1])


def _run_01on4k(monkeypatch, robots):
    """A recorded run, robot1 (Scout, CUTE, no ART), shortened: the robot comes up to the obstacle along
    y = x + 37.6 (the logged poses from 200.8 s), climbs it, backs off and stands at (-3.94, 35.84) from 224 s;
    from then on the planner's only answer is the stop's path of length 0 (start position not clear)."""
    b = _stepping_bridge(monkeypatch, robots)
    t, x = 200.0, -9.3
    _path(b, [(-9.3, 31.6, 0.0), (-3.7, 35.9, 0.3)], t)
    while x < -4.6:                                    # up to the obstacle and onto it, 0.5 m/s
        _step(monkeypatch, b, t, (x, 31.6 + 0.77 * (x + 9.3), 0.0, 0.65))
        t, x = t + 0.2, x + 0.1
    pose = (-3.94, 35.84, 0.43, -2.78)                  # backed off and settled
    _path(b, [pose[:3], pose[:3]], t)                    # PCI's answer to a stop: no path
    while t < 300.0:
        _step(monkeypatch, b, t, pose)
        if b.calls and b.calls[-1] == 'stop' and b.events[-1][0] == 'stalled':
            _path(b, [pose[:3], pose[:3]], t)
        t += 0.2
    return b


def test_01on4k_without_art_the_scout_goes_back_after_a_stall_restart_without_a_path(monkeypatch):
    b = _run_01on4k(monkeypatch, 'all')
    names = [name for name, _ in b.events]
    assert names.count('way_back_start') == 1
    stall, start = names.index('stalled'), names.index('way_back_start')
    assert start > stall and b.events[start][1]['no_path']             # (a): no path since the restart
    target = b.events[start][1]['target']
    assert ((target[0] + 3.94) ** 2 + (target[1] - 35.84) ** 2) ** 0.5 >= 3.0
    assert target[0] < -5.5                                             # on the way it came, before the obstacle
    wp = b.waypoint_pub.sent[-1].point
    assert (wp.x, wp.y) == pytest.approx(tuple(target[:2]), abs=1e-3)   # the waypoint the local planner gets


def test_01on4k_with_art_only_the_scout_waits_where_it_stands_as_before(monkeypatch):
    b = _run_01on4k(monkeypatch, 'art')
    names = [name for name, _ in b.events]
    assert names.count('stalled') >= 1 and not any(name.startswith('way_back') for name in names)


def test_without_a_stall_nothing_changes(monkeypatch):
    """dNyG2D / pGIppP (ours, ours_no_rssi): the Scout had paths all the way; no request, no way back."""
    b = _stepping_bridge(monkeypatch, 'all')
    _path(b, [(0.0, 0.0, 0.0), (20.0, 0.0, 0.0)], 0.0)
    t, x = 0.0, 0.0
    while x < 18.0:
        _step(monkeypatch, b, t, (x, 0.0, 0.0, 0.0))
        t, x = t + 0.2, x + 0.1
    assert b.way_back.waiting is None and not any(name.startswith('way_back') for name, _ in b.events)


def test_short_track_takes_the_farthest_point_left_with_the_nav_fix():
    """SKID_ANYMAL_NAV_FIX (F5): a recorded run, the whole track within 3 m of the robot gave way_back_no_track."""
    for short in (False, True):
        w = bridge.WayBack(3.0, 30.0, 60.0, 10.0, no_repeat=True, short_track=short)
        for x in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5):
            w.record((x, 0.0))
        pose = (2.5, 0.2)
        w.asked_again(0.0, pose)
        target, event = w.step(10.5, pose)
        if short:
            assert event == 'start' and target == (0.0, 0.0)    # the farthest point, 2.5 m away
        else:
            assert event == 'no_track' and target is None
    w = bridge.WayBack(3.0, 30.0, 60.0, 10.0, short_track=True)
    for x in (0.0, 0.3, 0.6):
        w.record((x, 0.0))
    w.asked_again(0.0, (0.6, 0.0))
    assert w.step(10.5, (0.6, 0.0)) == (None, 'no_track')      # nothing leave_m (1 m) away: as before


def test_refusal_loop_starts_the_way_back_after_stall_s_without_motion():
    """SKID_ANYMAL_NAV_FIX (F6): a recorded run, motion last at 136 s, refusals at 156-232 s; with stall_s 40 the
    loop is found at 176.x s (the first refusal after the motion counts) and the way back starts at once."""
    assert not bridge.refusal_loop(170.0, 136.0, 156.4, 40.0)
    assert bridge.refusal_loop(176.5, 136.0, 156.4, 40.0)
    assert not bridge.refusal_loop(176.5, 136.0, None, 40.0)          # no refusal: the stall watchdog's case
    assert not bridge.refusal_loop(176.5, 136.0, 120.0, 40.0)         # refused before it moved: not this loop
    w = bridge.WayBack(3.0, 30.0, 60.0, 10.0, short_track=True)
    for x in (0.0, 0.5, 1.0, 1.5, 2.0):
        w.record((x, 0.0))
    w.force(176.5, (2.0, 0.0))
    target, event = w.step(176.6, (2.0, 0.0))
    assert event == 'start' and target == (0.0, 0.0)
    off = bridge.WayBack(0.0, 30.0, 60.0, 10.0)                          # way back off: force does nothing
    off.force(1.0, (0.0, 0.0))
    assert off.step(1.1, (0.0, 0.0)) == (None, None)


def test_the_switch_sets_the_short_track_way_back(monkeypatch):
    assert not _bridge(monkeypatch, {'~art_navigation': True}).way_back.short_track
    b = _bridge(monkeypatch, {'~art_navigation': True, '~anymal_nav_fix': True})
    assert b.way_back.short_track and b.nav_fix and b.moved_at is None
