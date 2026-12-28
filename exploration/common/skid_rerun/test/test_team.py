"""Team map placement from one robot's merge state and the merge events (skid_rerun.team)."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'python'))
from skid_rerun import frames  # noqa: E402
from skid_rerun.team import MergeState, StateEvents, TeamPlacement  # noqa: E402

ROBOTS = ['robot1', 'robot2', 'robot3']


def yaw_pose(x, y, yaw):
    return (np.array([x, y, 0.0]), frames.quat_from_rpy(0.0, 0.0, yaw))


def close(a, b):
    d, r = frames.distance(a, b)
    return d < 1e-9 and r < 1e-6


def test_own_frames_until_a_state_arrives():
    team = TeamPlacement(ROBOTS, 'robot1', duration=1.0)
    for r in ROBOTS:
        assert close(team.pose(r, 5.0), frames.IDENTITY)
        assert not team.placed(r, 5.0)


def test_placed_by_the_estimating_robot_only():
    team = TeamPlacement(ROBOTS, 'robot1', duration=1.0)
    T12 = yaw_pose(10.0, -4.0, 0.5)
    # robot2's own estimate (anchor robot2) does not move the Team map
    assert team.update(1.0, MergeState('robot2', {'robot1': frames.inverse(T12)})) == []
    assert close(team.pose('robot1', 3.0), frames.IDENTITY)
    # robot1's state, without robot1 itself listed: robot1 stays, robot2 moves to T(robot1/map <- robot2/map)
    started = team.update(2.0, MergeState('robot1', {'robot2': T12}))
    assert started == ['robot2']
    assert close(team.pose('robot1', 3.5), frames.IDENTITY)
    assert team.moving(2.5)
    mid = team.pose('robot2', 2.5)
    assert 0.0 < np.linalg.norm(mid[0]) < np.linalg.norm(T12[0])
    assert close(team.pose('robot2', 3.5), T12)
    assert team.placed('robot2', 3.5) and team.placed('robot1', 3.5) and not team.placed('robot3', 3.5)
    assert close(team.pose('robot3', 3.5), frames.IDENTITY)


def test_replaced_after_reoptimisation_and_dropped():
    team = TeamPlacement(ROBOTS, 'robot1', duration=1.0)
    T12, T13 = yaw_pose(10.0, -4.0, 0.5), yaw_pose(-3.0, 8.0, -1.0)
    team.update(1.0, MergeState('robot1', {'robot1': frames.IDENTITY, 'robot2': T12, 'robot3': T13}))
    assert close(team.pose('robot3', 2.5), T13)
    # the back end re-optimised: robot2 moved by 2 m, robot3 by a millimetre (below the threshold: not animated)
    T12b = yaw_pose(12.0, -4.0, 0.52)
    T13b = (T13[0] + [0.001, 0.0, 0.0], T13[1])
    started = team.update(5.0, MergeState('robot1', {'robot2': T12b, 'robot3': T13b}))
    assert started == ['robot2']
    assert close(team.pose('robot2', 5.0), T12)  # starts where it is drawn
    assert close(team.pose('robot2', 6.5), T12b)
    assert team.updates == 2
    # robot3 no longer held: back to its own frame at the origin
    assert team.update(8.0, MergeState('robot1', {'robot2': T12b})) == ['robot3']
    assert close(team.pose('robot3', 9.5), frames.IDENTITY)
    assert close(team.pose('robot2', 9.5), T12b)


def test_other_estimating_robot():
    team = TeamPlacement(ROBOTS, 'robot2', duration=0.0)
    T21 = yaw_pose(-5.0, 1.0, 0.0)
    team.update(1.0, MergeState('robot1', {'robot2': yaw_pose(1, 1, 0)}))
    assert close(team.pose('robot2', 1.0), frames.IDENTITY)
    team.update(2.0, MergeState('robot2', {'robot1': T21}))
    assert close(team.pose('robot1', 2.0), T21)
    assert close(team.pose('robot2', 2.0), frames.IDENTITY)


def test_from_lists():
    s = MergeState.from_lists('robot1', ['robot1', 'robot2'], [frames.IDENTITY, yaw_pose(1, 2, 0)], 3, True)
    assert s.anchor == 'robot1' and set(s.aligned) == {'robot1', 'robot2'} and s.rejected == 3 and s.all_aligned


def test_state_events():
    ev = StateEvents('robot1')
    assert ev.update(MergeState('robot1', {'robot1': frames.IDENTITY})) == []
    out = ev.update(MergeState('robot1', {'robot1': frames.IDENTITY, 'robot2': yaw_pose(1, 0, 0)}, rejected=0))
    assert out == [('merge_accepted', 'robot1', 'robot1 holds a frame for robot2')]
    assert ev.update(MergeState('robot1', {'robot2': yaw_pose(2, 0, 0)}, rejected=0)) == []  # moved only
    out = ev.update(MergeState('robot2', {'robot1': yaw_pose(1, 0, 0)}, rejected=2))
    assert [k for k, _, _ in out] == ['merge_accepted']
    out = ev.update(MergeState('robot2', {'robot1': yaw_pose(1, 0, 0)}, rejected=4))
    assert out == [('merge_rejected', 'robot2', 'robot2 rejected 2 alignment(s)')]
    out = ev.update(MergeState('robot1', {'robot2': yaw_pose(2, 0, 0), 'robot3': yaw_pose(0, 3, 0)},
                               all_aligned=True))
    assert [k for k, _, _ in out] == ['merge_accepted', 'verified_joint_map']
    assert ev.update(MergeState('robot1', {'robot2': yaw_pose(2, 0, 0), 'robot3': yaw_pose(0, 3, 0)},
                                all_aligned=True)) == []
    out = ev.update(MergeState('robot1', {'robot2': yaw_pose(2, 0, 0)}))
    assert out == [('merge_rejected', 'robot1', 'robot1 dropped its frame for robot3')]
