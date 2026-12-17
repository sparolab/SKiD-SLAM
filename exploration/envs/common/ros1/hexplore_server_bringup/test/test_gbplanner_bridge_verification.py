"""When the merge server's verification drive replaces the planner in gbplanner_robot_bridge.py
(~merge_verification, HEX_MERGE_VERIFY=on). Needs rospy to import the bridge; no ROS master.

    python3 -m pytest -p no:cacheprovider ros1/server/hexplore_server_bringup/test/test_gbplanner_bridge_verification.py
"""
import os
import sys

import pytest

sys.dont_write_bytecode = True
pytest.importorskip('rospy')
pytest.importorskip('trajectory_msgs')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import gbplanner_robot_bridge as bridge  # noqa: E402


def test_nothing_without_the_flag_or_without_goals():
    v = bridge.VerificationDrive(fresh_s=1.0)
    assert v.step(10.0) == (None, None)
    v.set_goal(3.0, 4.0, 0.5, 10.0)                      # goals but no flag (a stray publisher)
    assert v.step(10.1) == (None, None) and not v.driving
    w = bridge.VerificationDrive(fresh_s=1.0)
    w.set_active(True)                                   # the latched flag, the first goal not there yet
    assert w.step(10.0) == (None, None) and not w.driving and w.count == 0


def test_a_drive_starts_once_follows_the_newest_goal_and_ends_once():
    v = bridge.VerificationDrive(fresh_s=1.0)
    v.set_active(True)
    v.set_goal(3.0, 4.0, 0.5, 10.0)
    assert v.step(10.1) == ((3.0, 4.0, 0.5), 'start') and v.count == 1      # the caller stops the planner here
    assert v.step(10.3) == ((3.0, 4.0, 0.5), None)
    v.set_goal(5.0, 4.0, 0.5, 10.4)                      # the server moves the goal along the other robot's track
    assert v.step(10.5) == ((5.0, 4.0, 0.5), None)
    v.set_active(False)                                  # joined, or given up: released
    assert v.step(10.7) == (None, 'end') and not v.driving                  # the caller takes the hold up again here
    assert v.step(10.9) == (None, None)
    v.set_goal(6.0, 4.0, 0.5, 11.0)                      # a late goal after the release is not followed
    assert v.step(11.1) == (None, None)


def test_goals_that_stop_coming_end_the_drive_and_a_new_one_is_a_new_drive():
    v = bridge.VerificationDrive(fresh_s=1.0)
    v.set_active(True)
    v.set_goal(3.0, 4.0, 0.5, 10.0)
    assert v.step(10.2)[1] == 'start'
    assert v.step(11.0) == ((3.0, 4.0, 0.5), None)       # 1.0 s old: still followed
    assert v.step(11.3) == (None, 'end')                 # the server has gone silent: the robot is not left driving
    assert v.step(12.0) == (None, None)
    v.set_goal(3.5, 4.0, 0.5, 20.0)
    assert v.step(20.1) == ((3.5, 4.0, 0.5), 'start') and v.count == 2
    assert v.step(19.0) == (None, 'end')                 # clock set back (a goal "from the future"): not followed


def test_an_unreachable_goal_is_reported_once():
    v = bridge.VerificationDrive()
    v.set_active(True)
    v.set_goal(3.0, 4.0, 0.5, 10.0)
    goal, _ = v.step(10.1)
    assert v.unreachable(goal) and not v.unreachable(goal)
    assert not v.unreachable((3.1, 4.1, 0.5))            # the same place
    assert v.unreachable((6.0, 4.0, 0.5))                # the next goal
    v.set_active(False)
    v.step(10.2)
    v.set_active(True)
    v.set_goal(6.0, 4.0, 0.5, 30.0)
    assert v.step(30.1)[1] == 'start' and v.unreachable((6.0, 4.0, 0.5))    # a new drive reports again
