import math

import numpy as np
import pytest

from skid_muitare.merge.active_merge import ActiveMerge, ActiveMergeParams, State, Track
from skid_muitare.merge.inner_connection import ConnectionParams, inner_connection
from skid_muitare.merge.trajectory import invert, transform_points

CONN = ConnectionParams()
D = 0.05


def pose(x, y, yaw):
    T = np.eye(4)
    T[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    T[:2, 3] = [x, y]
    return T


T_AGENT_OTHER = pose(4.0, -7.0, 1.1)


def scene(other_beyond=40):
    """The agent drove x = 0 .. 60 at z = 0.4. The other robot crossed that line at x = 10 .. 15
    (the overlap) and went on north. Its key poses are stored in its own frame, at z = 0.9."""
    own = Track(range(61), [[float(x), 0.0, 0.4] for x in range(61)])
    in_agent_frame = [[10.0 + i, 0.0, 0.9] for i in range(6)] + [[15.0, float(j), 0.9] for j in range(1, other_beyond + 1)]
    other = Track(range(100, 100 + len(in_agent_frame)), transform_points(invert(T_AGENT_OTHER), in_agent_frame))
    return own, other


def make(now=0.0, length=6, params=ActiveMergeParams(), conn=CONN, other_beyond=40):
    own, other = scene(other_beyond)
    merge = ActiveMerge('robot1', 'robot2', T_AGENT_OTHER, inner_connection(D, length, conn), D, length,
                        own_overlap=range(10, 16), other_overlap=range(100, 106), now=now, conn=conn, params=params)
    return merge, own, other


def drive(merge, own, other, position, seconds, speed=1.0, dt=0.5, start=0.0, hook=None):
    """Move towards each waypoint at ``speed``. Returns (final position, time, states seen)."""
    position = np.array(position, dtype=float)
    states, t = [merge.state], start
    while t < start + seconds:
        t += dt
        waypoint = merge.step(t, position, own, other)
        if merge.state != states[-1]:
            states.append(merge.state)
        if waypoint is None:
            break
        gap = waypoint - position
        distance = np.linalg.norm(gap[:2])
        if distance > 1e-9:
            position[:2] += gap[:2] / distance * min(speed * dt, distance)
        if hook is not None:
            hook(merge, position, t)
    return position, t, states


def grow_with_travel(merge, position, t):
    """A selector that matches one more keyframe for every metre driven beyond the overlap."""
    if merge.state == State.ACTIVE_MERGE:
        length = 6 + int(merge.travelled)
        if length > merge.length:
            merge.update_connection(inner_connection(D, length, merge.conn), D, length, [], [])


def test_returns_along_its_own_trajectory_then_follows_the_other_robot_until_merged():
    merge, own, other = make()
    seen = []

    def hook(m, position, t):
        seen.append((m.state, position.copy()))
        grow_with_travel(m, position, t)
        if m.merge_ready:
            m.finish(True)

    position, t, states = drive(merge, own, other, [60.0, 0.0, 0.4], 400.0, hook=hook)
    assert states == [State.BACK_TO_OVERLAP, State.ACTIVE_MERGE, State.MERGED]
    back = np.array([p for s, p in seen if s == State.BACK_TO_OVERLAP])
    # The way back stays on the agent's own trajectory (y = 0) and ends at the overlap.
    assert np.abs(back[:, 1]).max() < 1e-6 and back[:, 0].min() < 15.0 + 3.0 + 1.0
    active = np.array([p for s, p in seen if s == State.ACTIVE_MERGE])
    # Active merging follows the other robot's key poses north, outside the overlap.
    assert active[-1, 1] > 10.0 and abs(active[-1, 0] - 15.0) < 1.0
    assert merge.w >= CONN.w_thresh and merge.reason == 'merged'
    assert merge.step(t + 1, position, own, other) is None


def test_waypoints_keep_the_agents_own_height():
    merge, own, other = make()
    position = np.array([60.0, 0.0, 0.4])
    assert merge.step(0.5, position, own, other)[2] == pytest.approx(0.4)
    position = np.array([15.5, 0.0, 0.4])
    waypoint = merge.step(1.0, position, own, other)
    assert merge.state == State.ACTIVE_MERGE and waypoint[2] == pytest.approx(0.4)


def test_overlap_is_invalid_when_the_inner_connection_does_not_grow():
    merge, own, other = make()
    position, t, states = drive(merge, own, other, [20.0, 0.0, 0.4], 400.0, speed=0.25)
    assert states == [State.BACK_TO_OVERLAP, State.ACTIVE_MERGE, State.INVALID]
    assert merge.reason == 'verification_gain_below_threshold'
    assert merge.gain < CONN.gain_thresh
    # Eq. 3 counts the time since the agent started to extend the overlap (it got there after 8 s)
    assert t == pytest.approx(8.0 + CONN.gain_budget_s, abs=1.5) and 25.0 < merge.travelled < 31.0


def test_the_gain_falls_by_time_also_for_a_standing_agent():
    merge, own, other = make()
    position, t, states = drive(merge, own, other, [12.0, 0.0, 0.4], 400.0, speed=0.0)
    assert states[-1] == State.INVALID and merge.reason == 'verification_gain_below_threshold'
    assert t == pytest.approx(CONN.gain_budget_s, abs=1.5) and merge.travelled == 0.0


def test_a_rise_of_the_inner_connection_allows_more_time():
    merge, own, other = make()
    position = np.array([12.0, 0.0, 0.4])
    merge.step(0.5, position, own, other)
    assert merge.state == State.ACTIVE_MERGE and merge.w0 == pytest.approx(inner_connection(D, 6, CONN))
    merge.update_connection(inner_connection(D, 19, CONN), D, 19, [], [])
    rise = merge.w - merge.w0
    assert 0.4 < rise < 0.5 and not merge.merge_ready
    assert merge.step(0.5 + CONN.gain_budget_s * (1 + rise / 2) - 1.0, position, own, other) is not None
    assert merge.step(0.5 + CONN.gain_budget_s * (1 + rise / 2) + 1.0, position, own, other) is None
    assert merge.reason == 'verification_gain_below_threshold'


def test_a_robot_that_cannot_get_back_gives_up_after_the_time_limit():
    params = ActiveMergeParams(back_timeout_s=30.0)
    merge, own, other = make(params=params)
    position, t, states = drive(merge, own, other, [60.0, 0.0, 0.4], 100.0, speed=0.0)
    assert states == [State.BACK_TO_OVERLAP, State.INVALID] and merge.reason == 'back_to_overlap_timeout'
    assert t == pytest.approx(30.5, abs=0.6)


def test_without_a_key_pose_outside_the_overlap_the_agent_waits_then_gives_up():
    conn = ConnectionParams(gain_budget_s=1e9)
    params = ActiveMergeParams(no_target_timeout_s=10.0)
    merge, own, other = make(params=params, conn=conn, other_beyond=0)
    position = np.array([12.0, 0.0, 0.4])
    waypoint = merge.step(1.0, position, own, other)
    assert merge.state == State.ACTIVE_MERGE and np.allclose(waypoint, position)
    assert merge.step(5.0, position, own, other) is not None
    assert merge.step(12.0, position, own, other) is None
    assert merge.state == State.INVALID and merge.reason == 'no_key_pose_outside_overlap'


def test_new_key_poses_of_the_other_robot_are_followed():
    merge, own, other = make(other_beyond=0, conn=ConnectionParams(gain_budget_s=1e9))
    position = np.array([14.0, 0.0, 0.4])
    assert np.allclose(merge.step(1.0, position, own, other), position)
    _, longer = scene(other_beyond=10)
    waypoint = merge.step(2.0, position, own, longer)
    assert waypoint is not None and waypoint[1] > 0.5


def test_the_agent_plans_a_dist_frame_viewpoints_of_the_other_robot():
    # Eq. 2: L_thresh - L_t of them, outside the overlap, the closest first
    for length, count in ((3, 18), (6, 15), (14, 7), (19, 2)):
        merge, own, other = make(length=length)
        merge.step(1.0, np.array([15.0, -1.5, 0.4]), own, other)
        assert 20 - length < merge.a_dist < 20 - length + 0.1 and merge.planned == count
        planned = [e for e in merge.events if e['event'] == 'frame_viewpoints_path']
        assert planned[-1]['frame_viewpoints'] == count and planned[-1]['a_dist'] == merge.a_dist
        # the other robot went north from (15, 0): its next key poses, one metre apart, in order
        assert np.allclose(merge.path, [[15.0, float(j), 0.9] for j in range(1, count + 1)], atol=1e-6)
    few, own, other = make(length=6, other_beyond=4)
    few.step(1.0, np.array([15.0, -1.5, 0.4]), own, other)
    assert few.planned == 4                               # no more than there are


def test_after_the_planned_frame_viewpoints_the_agent_goes_on_while_the_connection_is_below_its_threshold():
    merge, own, other = make(length=17, conn=ConnectionParams(gain_budget_s=1e9))
    position, t, states = drive(merge, own, other, [15.0, 0.0, 0.4], 30.0)
    assert merge.planned >= 1 and position[1] > 12.0 and merge.state == State.ACTIVE_MERGE
    assert sum(e['event'] == 'frame_viewpoints_path' for e in merge.events) > 2


def test_visited_key_poses_are_not_targeted_again():
    merge, own, other = make(conn=ConnectionParams(gain_budget_s=1e9))
    position, t, states = drive(merge, own, other, [15.0, 0.0, 0.4], 12.0)
    assert position[1] > 5.0
    merge.update_connection(merge.w, D, merge.length, [], [])     # forces a new look-ahead path
    waypoint = merge.step(t + 0.5, position, own, other)
    assert waypoint[1] > position[1]


def test_a_new_transform_moves_the_targets():
    merge, own, other = make(conn=ConnectionParams(gain_budget_s=1e9))
    position = np.array([15.0, 0.0, 0.4])
    first = merge.step(1.0, position, own, other)
    shift = np.eye(4)
    shift[0, 3] = 2.0
    merge.update_transform(shift @ T_AGENT_OTHER)
    second = merge.step(1.5, position, own, other)
    assert second[0] == pytest.approx(first[0] + 2.0, abs=1e-6)


def test_overlap_that_left_the_history_ends_the_merge():
    merge, own, other = make()
    empty = Track()
    assert merge.step(1.0, np.array([60.0, 0.0, 0.4]), empty, empty) is None
    assert merge.state == State.INVALID and merge.reason == 'overlap_no_longer_in_history'


def test_back_to_overlap_heads_for_the_other_robots_overlap_when_the_own_one_is_gone():
    merge, own, other = make()
    recent = Track(range(40, 61), [[float(x), 0.0, 0.4] for x in range(40, 61)])
    waypoint = merge.step(1.0, np.array([60.0, 0.0, 0.4]), recent, other)
    assert merge.state == State.BACK_TO_OVERLAP
    assert np.allclose(waypoint[:2], [15.0, 0.0], atol=1e-6)


def test_an_overlap_at_its_threshold_waits_for_its_registration():
    merge, own, other = make()
    position = np.array([15.0, 0.0, 0.4])
    merge.step(1.0, position, own, other)
    merge.update_connection(inner_connection(D, 40, CONN), D, 40, [], [])
    assert merge.merge_ready
    position, t, states = drive(merge, own, other, position, 80.0, start=1.0)
    assert merge.state == State.ACTIVE_MERGE          # waits for the registration of the long overlap
    merge.finish(True)
    assert merge.state == State.MERGED and merge.done


def test_an_overlap_at_its_threshold_without_a_registration_ends_by_the_gain_and_stays_ready():
    merge, own, other = make()
    position = np.array([15.0, 0.0, 0.4])
    merge.step(1.0, position, own, other)
    merge.update_connection(inner_connection(D, 40, CONN), D, 40, [], [])
    position, t, states = drive(merge, own, other, position, 400.0, start=1.0)
    assert merge.state == State.INVALID and merge.reason == 'verification_gain_below_threshold' and merge.merge_ready
    assert t == pytest.approx(1.0 + CONN.gain_budget_s * (1 + (merge.w - merge.w0) / 2), abs=1.5)


def test_finish_is_final():
    merge, own, other = make()
    merge.finish(False, 'cancelled')
    merge.finish(True)
    assert merge.state == State.INVALID and merge.reason == 'cancelled'


def test_parameters_are_checked():
    with pytest.raises(ValueError):
        ActiveMergeParams(back_timeout_s=0.0)
    with pytest.raises(ValueError):
        ActiveMergeParams(reach_radius_m=0.0)
    with pytest.raises(ValueError):
        Track([1, 2], [[0, 0, 0]])
