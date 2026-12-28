"""SKID_ANYMAL_NAV_FIX in art_nav_adapter.py (F2: the turn for the previous goal is kept over a goal change). Needs
rospy and nav_msgs to import the adapter; no ROS master.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/test_art_nav_adapter_fix.py
"""
import math
import os
import sys
import threading

import pytest

sys.dont_write_bytecode = True
rospy = pytest.importorskip('rospy')
nav_msgs = pytest.importorskip('nav_msgs.msg')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import art_nav_adapter as adapter  # noqa: E402
import art_nav_core as core  # noqa: E402


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _Grid:
    def ground_pose(self, x, y, yaw, radius):
        return 0.0, 0.0, 0.0


class _Plan:
    """ART's plan service: a straight path from the robot to the target."""
    def wait_for_service(self, timeout=None):
        pass

    def __call__(self, start, goal, tolerance):
        out = type('Answer', (), {})()
        out.plan = nav_msgs.Path()
        for f in (0.0, 0.5, 1.0):
            p = adapter.PoseStamped()
            p.pose.position.x = start.pose.position.x + f * (goal.pose.position.x - start.pose.position.x)
            p.pose.position.y = start.pose.position.y + f * (goal.pose.position.y - start.pose.position.y)
            out.plan.poses.append(p)
        return out


@pytest.fixture
def sim_time():
    rospy.rostime.set_rostime_initialized(True)
    rospy.rostime._set_rostime(rospy.Time(100.0))
    yield
    rospy.rostime.set_rostime_initialized(False)


def _adapter(nav_fix):
    a = adapter.Adapter.__new__(adapter.Adapter)
    a.lock, a.nav = threading.RLock(), core.Navigator(core.Config())
    a.nav_fix, a.goal_fix, a.turned, a.following = nav_fix, False, None, None
    a.path_cut, a.path_step, a.normal_radius, a.keep_corridor, a.keep_max, a.keep_ahead = 4.0, 0.1, 0.5, 0.15, 10.0, 2.0
    a.failure_dir = ''
    a.refusal_dir, a.map_frame, a.map_counts, a.last_look, a.last_stop_path = '', 'robot2/map', {}, None, None
    a.plan_srv, a.target_pub, a.path_pub, a.map_path_pub = _Plan(), _Pub(), _Pub(), _Pub()
    a.events = []
    a.event = lambda name, **fields: a.events.append((name, fields))
    return a


def _plan(a, goal_id, target, pose):
    a.pose = pose
    a.nav.goal_id = goal_id
    a.nav.result = lambda *args, **kwargs: True
    a.plan(dict(pose=pose, grid=_Grid(), target=target, goal_id=goal_id, back=0.0, clipped=False,
                stamp=rospy.Time.now()))
    return a.events[-1][1]['decision']


@pytest.mark.parametrize('nav_fix', [False, True])
def test_a_new_goal_behind_on_the_other_side_does_not_reverse_the_turn(sim_time, nav_fix):
    """Robot at the origin heading 0, turning left towards goal 11 behind-left (bearing +150 deg); goal 12 comes
    behind-right (-150 deg), the robot stood for the goal change in between."""
    a = _adapter(nav_fix)
    pose = (0.0, 0.0, 0.4, 0.0, 0.0, 0.0)
    left = (2.0 * math.cos(math.radians(150)), 2.0 * math.sin(math.radians(150)), 0.0)
    right = (left[0], -left[1], 0.0)
    assert _plan(a, 11, left, pose) == 'new' and a.following['goal_id'] == 11
    a.nav.goal_id = 12
    a.publish_stop(rospy.Time.now())                              # the goal change: no path yet for goal 12
    assert a.following is None
    decision = _plan(a, 12, right, pose)
    if nav_fix:
        assert decision == 'keep_turning' and a.following['goal_id'] == 11   # the turn to the left goes on
        sent = a.path_pub.sent[-1].poses
        assert math.atan2(sent[-1].pose.position.y, sent[-1].pose.position.x) > 0.0
    else:
        assert decision == 'new' and a.following['goal_id'] == 12            # as before: turned round to the right


def test_a_new_goal_ahead_is_taken_at_once_with_the_fix(sim_time):
    a = _adapter(True)
    pose = (0.0, 0.0, 0.4, 0.0, 0.0, 0.0)
    _plan(a, 11, (-1.7, 1.0, 0.0), pose)
    a.nav.goal_id = 12
    a.publish_stop(rospy.Time.now())
    assert _plan(a, 12, (2.0, 0.3, 0.0), pose) == 'new' and a.following['goal_id'] == 12
