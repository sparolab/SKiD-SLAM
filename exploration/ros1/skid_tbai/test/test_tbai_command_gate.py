"""What tbai_supervisor.py passes on of /<robot>/cmd_vel and when it changes the gait (CommandGate).
Needs rospy and tbai_ros_msgs to import the supervisor; no ROS master.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_tbai/test/test_tbai_command_gate.py
"""
import os
import sys

import pytest

sys.dont_write_bytecode = True
pytest.importorskip('rospy')
pytest.importorskip('tbai_ros_msgs')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import tbai_supervisor as sup  # noqa: E402

ZERO = (0.0, 0.0, 0.0)
GO = (0.3, 0.0, 0.1)


def gate():
    return sup.CommandGate(timeout_s=0.5, idle_stance_s=1.0, gait_delay_s=0.2)


def test_nothing_reaches_tbai_before_the_robot_stands():
    g = gate()
    for state in ('boot', 'place', 'stand', 'wbc', 'fall'):
        assert g.step(10.0, state, GO, 10.0) == (None, ZERO)


def test_standing_without_a_command_stays_in_the_stance():
    g = gate()
    assert g.step(10.0, 'standing', ZERO, 10.0) == (None, ZERO)
    assert g.step(10.0, 'standing', (0.0005, 0.0, 0.0), 10.0) == (None, ZERO)       # below 1 mm/s: zero
    assert g.step(10.0, 'standing', GO, -1e9) == (None, ZERO)                        # never received


def test_first_command_switches_to_the_trot_and_is_passed_on_after_the_delay():
    g = gate()
    assert g.step(10.00, 'standing', GO, 10.00) == (('walking', sup.TROT), ZERO)
    assert g.step(10.05, 'walking', GO, 10.05) == (None, ZERO)
    assert g.step(10.15, 'walking', GO, 10.15) == (None, ZERO)
    assert g.step(10.25, 'walking', GO, 10.25) == (None, GO)
    assert g.step(12.00, 'walking', (0.0, 0.0, -0.2), 12.00) == (None, (0.0, 0.0, -0.2))    # a turn on the spot walks too


def test_an_old_command_counts_as_zero():
    g = gate()
    g.step(10.0, 'standing', GO, 10.0)
    assert g.step(10.4, 'walking', GO, 10.0) == (None, GO)
    assert g.step(10.6, 'walking', GO, 10.0) == (None, ZERO)                         # 0.6 s old: tbai gets zero


def test_back_to_the_stance_after_the_idle_time_and_not_before():
    g = gate()
    g.step(10.0, 'standing', GO, 10.0)
    assert g.step(11.0, 'walking', GO, 11.0) == (None, GO)
    assert g.step(11.5, 'walking', ZERO, 11.5) == (None, ZERO)                       # stopping: still the trot
    assert g.step(12.0, 'walking', ZERO, 12.0) == (None, ZERO)
    assert g.step(12.05, 'walking', ZERO, 12.05) == (('standing', sup.STANCE), ZERO)
    assert g.step(12.10, 'standing', ZERO, 12.10) == (None, ZERO)


def test_a_command_within_the_idle_time_keeps_the_trot_without_a_new_delay():
    g = gate()
    g.step(10.0, 'standing', GO, 10.0)
    g.step(11.0, 'walking', GO, 11.0)
    assert g.step(11.8, 'walking', ZERO, 11.8) == (None, ZERO)
    assert g.step(11.9, 'walking', GO, 11.9) == (None, GO)                           # no switch, no delay
    assert g.step(12.8, 'walking', ZERO, 12.8) == (None, ZERO)                       # idle counted from 11.9
    assert g.step(13.0, 'walking', ZERO, 13.0) == (('standing', sup.STANCE), ZERO)


def test_after_a_fall_the_next_command_starts_with_the_trot_again():
    g = gate()
    g.step(10.0, 'standing', GO, 10.0)
    g.step(11.0, 'walking', GO, 11.0)
    assert g.step(11.1, 'fall', GO, 11.1) == (None, ZERO)
    assert g.step(20.0, 'standing', GO, 20.0) == (('walking', sup.TROT), ZERO)       # set upright: standing again
    assert g.step(20.25, 'walking', GO, 20.25) == (None, GO)


def test_gait_schedules_are_tbai_s_trot_and_stance():
    assert sup.TROT == ([0.0, 0.35, 0.70], [9, 6])
    assert sup.STANCE == ([0.0, 0.5], [15])


def test_branch_names_the_rule_behind_every_output():
    # logging only (tbai_supervisor zero log): the outputs are unchanged, branch says which rule made them
    g = gate()
    assert g.step(10.0, 'wbc', GO, 10.0) == (None, ZERO) and g.branch == 'not_up:wbc'
    assert g.step(10.0, 'standing', GO, 10.0) == (('walking', sup.TROT), ZERO) and g.branch == 'gait_delay'
    assert g.step(10.3, 'walking', GO, 10.3) == (None, GO) and g.branch == 'pass'
    assert g.step(10.5, 'walking', GO, 9.9) == (None, ZERO) and g.branch == 'timeout'
    assert g.step(10.6, 'walking', ZERO, 10.6) == (None, ZERO) and g.branch == 'zero_input'
    assert g.step(12.0, 'walking', ZERO, 12.0) == (('standing', sup.STANCE), ZERO) and g.branch == 'idle_stance'
