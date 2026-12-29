"""CoopView on synthetic data: joining from the robot's own merge, rule 1 buffering, rule 2 pose mapping, release."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'python'))
from skid_coop import coop_logic as C  # noqa: E402


def pose(x, y, z, yaw):
    T = np.eye(4)
    c, s = math.cos(yaw), math.sin(yaw)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:3, 3] = [x, y, z]
    return T


def cells(*xyz, size=0.8):
    return np.array([[x, y, z, size] for x, y, z in xyz], np.float32)


def kinds(out, cls):
    return [o for o in out if isinstance(o, cls)]


def test_initial_latches_false():
    v = C.CoopView('robot1', ['robot2', 'robot3'])
    out = v.initial()
    assert out[0] == C.Joined(False)
    assert [o.mate for o in kinds(out, C.MateJoined)] == ['robot2', 'robot3']
    assert not any(o.value for o in kinds(out, C.MateJoined))


def test_not_joined_without_a_mate_frame():
    v = C.CoopView('robot1', ['robot2'])
    v.on_merge(['robot1'], [np.eye(4)])           # only itself
    assert v.tick(1.0) == []
    v.on_merge(['robot1', 'robot2'], [np.eye(4)])  # malformed: lists differ in length
    assert v.tick(1.5) == []
    assert not v.joined


def test_rule1_buffer_then_flush_then_forward():
    v = C.CoopView('robot1', ['robot2', 'robot3'])
    v.on_own_known('robot1/map')
    a, b = cells((1, 1, 0)), cells((2, 2, 0), (3, 3, 0))
    assert v.on_mate_known('robot2', a, 'robot2/map', 10.0) == []   # buffered from t = 0, not passed on
    assert v.on_mate_known('robot2', b, 'robot2/map', 12.0) == []
    assert v.on_mate_known('robot3', a, 'robot3/map', 12.0) == []
    T = pose(5, -2, 0.3, 0.4)                                        # robot1 <- robot2
    v.on_merge(['robot1', 'robot2'], [np.eye(4), T])
    out = v.tick(20.0)
    assert kinds(out, C.Joined) == [C.Joined(True)]
    assert kinds(out, C.MateJoined) == [C.MateJoined('robot2', True)]
    frames = kinds(out, C.MateFrame)
    assert len(frames) == 1 and frames[0].mate_frame == 'robot2/map' and frames[0].own_frame == 'robot1/map'
    assert np.allclose(frames[0].T, np.linalg.inv(T))                # robot2's frame <- robot1's frame
    known = kinds(out, C.TeamKnown)
    assert len(known) == 1 and known[0].frame == 'robot2/map'
    assert np.array_equal(known[0].points, np.concatenate([a, b]))  # all before the join, once, as announced
    assert [type(o) for o in out][-2:] == [C.MateFrame, C.TeamKnown]  # frame first, as the central relay
    assert kinds(v.tick(20.5), C.TeamKnown) == []                    # not again
    later = v.on_mate_known('robot2', cells((4, 4, 0)), 'robot2/map', 22.0)
    assert len(later) == 1 and later[0].frame == 'robot2/map'        # after the join: as it comes
    assert v.on_mate_known('robot3', a, 'robot3/map', 22.0) == []    # robot3 not in robot1's merge yet
    v.on_merge(['robot1', 'robot2', 'robot3'], [np.eye(4), T, pose(0, 9, 0, 1.0)])
    out = v.tick(23.0)
    assert kinds(out, C.Joined) == []                                # already joined (one-way, latched once)
    assert kinds(out, C.MateJoined) == [C.MateJoined('robot3', True)]
    assert sorted(o.mate for o in kinds(out, C.MateFrame)) == ['robot2', 'robot3']
    (k3,) = kinds(out, C.TeamKnown)
    assert k3.mate == 'robot3' and len(k3.points) == 2


def test_frames_periodic_and_refined():
    v = C.CoopView('robot1', ['robot2'], period_s=2.0)
    v.on_merge(['robot2'], [pose(1, 0, 0, 0)])                       # without its own entry: as given
    assert len(kinds(v.tick(0.0), C.MateFrame)) == 1
    assert kinds(v.tick(1.0), C.MateFrame) == []
    v.on_merge(['robot2'], [pose(1.1, 0, 0, 0)])                     # refined by the merge
    (f,) = kinds(v.tick(2.0), C.MateFrame)
    assert np.allclose(f.T, np.linalg.inv(pose(1.1, 0, 0, 0)))
    v.on_merge([], [])                                               # dropped: stays joined, no new frame
    assert v.tick(4.0) == [] and v.joined and v.mates['robot2'].joined


def test_four_robots_the_other_pair_joins_when_its_frames_come():
    v = C.CoopView('robot3', ['robot1', 'robot2', 'robot4'])
    eye, T = np.eye(4), pose(5, -2, 0, 0.4)
    v.on_merge(['robot3', 'robot4'], [eye, T])                       # its partner only
    assert kinds(v.tick(1.0), C.MateJoined) == [C.MateJoined('robot4', True)]
    assert kinds(v.on_mate_self('robot1', 'robot1/map', (1, 2, 0), 0.4, 1.5), C.MatePose) == []
    assert kinds(v.tick(1.5), C.MateJoined) == []
    v.on_merge(['robot3', 'robot1', 'robot2', 'robot4'], [eye, T, T, T])  # the pairs registered
    assert kinds(v.tick(2.0), C.MateJoined) == [C.MateJoined('robot1', True), C.MateJoined('robot2', True)]
    v.on_merge(['robot3'], [eye])                                    # a merge node started again: nobody leaves
    assert kinds(v.tick(2.5), C.MateJoined) == []
    assert all(m.joined and np.allclose(m.own_from_mate, T) for m in v.mates.values())
    assert len(kinds(v.on_mate_self('robot1', 'robot1/map', (1, 2, 0), 0.4, 3.0), C.MatePose)) == 1


def test_state_in_another_anchor_frame():
    T1, T2 = pose(3, 4, 0, 0.2), pose(-1, 7, 1, -0.5)               # anchor <- robot1, anchor <- robot2
    got = C.frames_of_state('robot1', ['robot0', 'robot1', 'robot2'], [np.eye(4), T1, T2])
    assert np.allclose(got['robot2'], np.linalg.inv(T1) @ T2)
    assert 'robot1' not in got


def test_rule2_mate_pose_in_own_frame():
    v = C.CoopView('robot2', ['robot1', 'robot3'])
    v.on_own_self('robot2/map')
    assert v.on_mate_self('robot1', 'robot1/map', (1, 2, 0), 0.7, 5.0) == []   # not joined: nothing
    T = pose(10, -3, 0.5, math.pi / 2)                               # robot2 <- robot1
    v.on_merge(['robot1', 'robot2'], [T, np.eye(4)])
    v.tick(6.0)
    (p,) = v.on_mate_self('robot1', 'robot1/map', (1, 2, 0), 0.7, 6.1)
    assert p.own_frame == 'robot2/map' and p.mate_frame == 'robot1/map' and p.speed == 0.7 and p.stamp == 6.1
    assert np.allclose(p.position, (10 - 2, -3 + 1, 0.5))
    assert v.on_mate_self('robot3', 'robot3/map', (0, 0, 0), 1.0, 6.2) == []  # robot3 not joined here


def test_release_mode_joins_but_passes_nothing():
    v = C.CoopView('robot1', ['robot2'], mode='release')
    v.on_mate_known('robot2', cells((1, 1, 1)), 'robot2/map', 1.0)
    v.on_merge(['robot2'], [np.eye(4)])
    out = v.tick(2.0)
    assert C.Joined(True) in out and C.MateJoined('robot2', True) in out
    assert kinds(out, C.MateFrame) == [] and kinds(out, C.TeamKnown) == []
    assert v.on_mate_known('robot2', cells((2, 2, 2)), 'robot2/map', 3.0) == []
    assert v.on_mate_self('robot2', 'robot2/map', (0, 0, 0), 1.0, 3.0) == []
    with pytest.raises(ValueError):
        C.CoopView('robot1', ['robot2'], mode='gt')


def test_quaternion_round_trip():
    class Q(object):
        def __init__(self, **kw):
            self.__dict__.update(kw)
    T = pose(1, 2, 3, 2.5) @ pose(0, 0, 0, 0)
    q = C.quaternion_of(T[:3, :3])
    back = C.matrix_of(Q(x=q[0], y=q[1], z=q[2], w=q[3]), Q(x=1, y=2, z=3))
    assert np.allclose(back, T)
