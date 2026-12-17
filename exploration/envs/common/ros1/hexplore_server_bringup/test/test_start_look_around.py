"""The ANYmal C's start-up look-around (scripts/start_look_around.py, HEX_ANYMAL_START_LOOK_AROUND=on). No ROS.

    python3 -m pytest -p no:cacheprovider ros1/server/hexplore_server_bringup/test/test_start_look_around.py
"""
import math
import os
import sys

import pytest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
from start_look_around import LookAround, yaw_of  # noqa: E402


def turn(core, t, rate, dt=0.05, until=None):
    """Simulate the robot following the yaw command; returns the time the core reported done."""
    yaw = core.last_yaw or 0.0
    while t < (until or 1e9):
        cmd = core.yaw_command()
        if cmd is None:
            return t
        yaw += rate * cmd / core.yaw_rate * dt if cmd else 0.0
        core.on_yaw(math.atan2(math.sin(yaw), math.cos(yaw)))
        t += dt
        core.step(t)
    return None


def test_stands_until_released_then_after_the_delay_turns_once_and_releases():
    core = LookAround(yaw_rate=0.35, delay_s=5.0)
    core.on_yaw(1.0)
    for t in (0.0, 10.0, 20.0):                       # no release: stand, planners held
        assert core.step(t) is None and core.yaw_command() == 0.0 and not core.start_signal(True)
    core.on_start(False, 21.0)
    assert core.state == LookAround.WAITING
    core.on_start(True, 22.0)
    assert core.step(26.9) is None and core.yaw_command() == 0.0     # still the delay
    assert core.step(27.0) == 'start' and core.yaw_command() == pytest.approx(0.35)
    assert not core.start_signal(True)
    done = turn(core, 27.0, 0.35)
    assert done == pytest.approx(27.0 + 2 * math.pi / 0.35, abs=0.5)  # about 18 s
    assert core.done and not core.timed_out and core.turned >= 2 * math.pi - 0.05
    assert core.yaw_command() is None                                # the follower's commands pass again
    assert core.start_signal(True) and not core.start_signal(False)  # then the controller's signal itself


def test_a_robot_that_does_not_turn_is_released_after_the_timeout():
    core = LookAround(yaw_rate=0.35, delay_s=0.0, timeout_s=60.0)
    core.on_yaw(0.0)
    core.on_start(True, 0.0)
    assert core.step(0.0) == 'start'
    assert turn(core, 0.0, 0.0, until=59.9) is None and not core.done
    assert core.step(60.1) == 'done' and core.timed_out and core.start_signal(True)


def test_wraps_through_pi_and_counts_only_the_turn():
    core = LookAround(delay_s=0.0)
    core.on_yaw(3.0)                                  # yaw before the turn is not counted
    core.on_start(True, 0.0)
    core.step(0.0)
    assert turn(core, 0.0, 0.35) is not None
    assert core.turned == pytest.approx(2 * math.pi, abs=0.05)


def test_a_turn_the_other_way_does_not_count():
    core = LookAround(delay_s=0.0, timeout_s=30.0)
    core.on_yaw(0.0)
    core.on_start(True, 0.0)
    core.step(0.0)
    assert turn(core, 0.0, -0.35, until=29.0) is None and core.turned < 0


def test_yaw_of_a_quaternion():
    class Q:
        def __init__(self, yaw):
            self.x = self.y = 0.0
            self.z, self.w = math.sin(yaw / 2), math.cos(yaw / 2)
    for y in (-3.0, -1.0, 0.0, 0.5, 3.1):
        assert yaw_of(Q(y)) == pytest.approx(y)


def test_rejects_nonsense():
    with pytest.raises(ValueError):
        LookAround(yaw_rate=0.0)
    with pytest.raises(ValueError):
        LookAround(delay_s=-1.0)
