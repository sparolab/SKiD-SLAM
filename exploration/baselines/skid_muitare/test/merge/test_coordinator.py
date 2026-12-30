import math

import numpy as np
import pytest

from skid_muitare.merge.active_merge import State
from skid_muitare.merge.coordinator import Coordinator, CoordinatorParams, MatchedSequence, Registration
from skid_muitare.merge.inner_connection import ConnectionParams, inner_connection
from skid_muitare.merge.trajectory import invert, transform_points

CONN = ConnectionParams()
D = 0.05
ROBOTS = ['robot1', 'robot2', 'robot3']


def pose(x, y, yaw):
    T = np.eye(4)
    T[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    T[:2, 3] = [x, y]
    return T


# p_robot1 = T12 p_robot2
T12 = pose(4.0, -7.0, 1.1)


def team(params=CoordinatorParams(), conn=CONN, robot1_at=30.0, robot2_north=30):
    """robot1 drove x = 0 .. 60 (ids 0 .. 60) and stands at x = robot1_at. robot2 crossed that line
    at x = 10 .. 15 (ids 100 .. 105) and went north (ids 106 ..); it stands at the end."""
    c = Coordinator(ROBOTS, conn=conn, params=params)
    for i in range(61):
        c.on_keyframe('robot1', i, [float(i), 0.0, 0.4])
    in_robot1 = [[10.0 + i, 0.0, 0.9] for i in range(6)] + [[15.0, float(j), 0.9] for j in range(1, robot2_north + 1)]
    in_robot2 = transform_points(invert(T12), in_robot1)
    for i, p in enumerate(in_robot2):
        c.on_keyframe('robot2', 100 + i, p)
    c.on_pose('robot1', [robot1_at, 0.0, 0.4])
    c.on_pose('robot2', in_robot2[-1])
    return c


def sequence(length, first=0, target='robot1', source='robot2', selection_id=1):
    pairs = [(10 + first + i, 100 + first + i) for i in range(length)]
    return MatchedSequence(target, source, pairs, length, D, selection_id=selection_id)


def registration(seq, accepted=True, T=T12, request_id=1):
    a, b = seq.representative
    return Registration(request_id, seq.target, seq.source, a, b, accepted, T)


def names(c):
    return [e['event'] for e in c.events]


def test_sequence_round_trips_through_its_message():
    s = MatchedSequence('robot1', 'robot2', [(1, 5), (2, 6)], 2, 0.03, [1, 2, 3], [5, 6], 12.5, 9)
    assert MatchedSequence.from_dict(s.to_dict()) == s
    assert s.representative == (2, 6)


def test_short_sequences_are_not_valid_matches():
    c = team()
    assert c.on_sequence(sequence(2), 1.0) == (False, 'too_short', 0.0)
    assert not c.active and names(c) == ['matched_sequence_removed']


def test_strong_overlap_is_merged_without_active_merging():
    c = team()
    strong = sequence(40)
    valid, _, w = c.on_sequence(strong, 1.0)
    assert valid and w >= CONN.w_thresh
    assert c.on_registration(registration(strong), 2.0) == ('forward', 'inner_connection_reached')
    assert not c.active and c.tick(3.0) == {}
    assert 'submap_merge' in names(c)


def test_weak_overlap_holds_the_merge_back_and_sends_the_closer_agent():
    c = team(robot1_at=30.0)          # robot1 is 15 m from the overlap, robot2 30 m
    weak = sequence(6)
    valid, _, w = c.on_sequence(weak, 1.0)
    assert valid and w < CONN.w_thresh and not c.active        # no rough transform yet
    assert c.on_registration(registration(weak), 2.0) == ('demote', 'inner_connection_below_threshold')
    merge = c.active[('robot1', 'robot2')]
    assert merge.agent == 'robot1' and merge.state == State.BACK_TO_OVERLAP
    assigned = [e for e in c.events if e['event'] == 'active_merge_assigned'][0]
    assert assigned['distance_to_overlap_m']['robot1'] == pytest.approx(15.0)
    assert assigned['distance_to_overlap_m']['robot2'] == pytest.approx(30.0)
    waypoints = c.tick(3.0)
    assert list(waypoints) == ['robot1'] and waypoints['robot1'][0] < 30.0


def test_the_source_robot_gets_waypoints_in_its_own_frame():
    c = team(robot1_at=60.0, robot2_north=20)     # robot1 45 m away, robot2 20 m
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak), 2.0)
    merge = c.active[('robot1', 'robot2')]
    assert merge.agent == 'robot2'
    assert np.allclose(merge.T, invert(T12))
    waypoint = c.tick(3.0)['robot2']
    # Back along its own key poses, which lie on x = 15 of robot1's frame.
    in_robot1 = transform_points(T12, [waypoint])[0]
    assert in_robot1[0] == pytest.approx(15.0, abs=1e-6) and in_robot1[1] < 20.0


def test_a_rejected_registration_gives_no_rough_transform_by_default():
    c = team()
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    assert c.on_registration(registration(weak, accepted=False), 2.0) == ('forward', 'registration_rejected')
    assert not c.active

    loose = team(params=CoordinatorParams(require_accepted_transform=False))
    loose.on_sequence(weak, 1.0)
    assert loose.on_registration(registration(weak, accepted=False), 2.0) == ('forward', 'registration_rejected')
    assert ('robot1', 'robot2') in loose.active
    # Without any transform there is nothing to follow.
    none = team(params=CoordinatorParams(require_accepted_transform=False))
    none.on_sequence(weak, 1.0)
    none.on_registration(registration(weak, accepted=False, T=None), 2.0)
    assert not none.active


def test_registration_before_its_sequence_is_not_merged():
    c = team()
    assert c.on_registration(registration(sequence(40)), 1.0) == ('demote', 'no_matched_sequence')
    assert c.on_registration(registration(sequence(40), T=np.full((4, 4), np.nan)), 1.0) == ('demote', 'no_transform')


def test_active_merge_ends_in_a_merge_once_the_overlap_is_long_enough():
    c = team(robot1_at=20.0)
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak), 2.0)
    position, t = np.array([20.0, 0.0, 0.4]), 2.0
    result = None
    while t < 300.0 and result is None:
        t += 0.5
        c.on_pose('robot1', position)
        waypoint = c.tick(t).get('robot1')
        assert waypoint is not None
        gap = waypoint - position
        if np.linalg.norm(gap[:2]) > 1e-9:
            position[:2] += gap[:2] / np.linalg.norm(gap[:2]) * min(0.5, np.linalg.norm(gap[:2]))
        merge = c.active[('robot1', 'robot2')]
        if merge.state == State.ACTIVE_MERGE:
            longer = sequence(6 + int(merge.travelled), selection_id=2)
            if longer.length > merge.length:
                c.on_sequence(longer, t)
                action = c.on_registration(registration(longer, request_id=longer.length), t)
                if action[0] == 'forward':
                    result = action
    assert result == ('forward', 'inner_connection_reached')
    assert 'inner_connection_reached' in names(c)
    c.on_pair_merged('robot1', 'robot2', t)
    assert not c.active and not c.busy and c.tick(t + 1) == {}
    finished = [e for e in c.events if e['event'] == 'active_merge_finished'][-1]
    assert finished['state'] == 'MERGED'
    # Robots in one sub-map are not matched again.
    assert c.on_sequence(sequence(40), t + 2)[1] == 'same_submap'
    assert c.on_registration(registration(sequence(40)), t + 3) == ('forward', 'already_merged')


def test_invalid_overlap_is_removed_and_not_tried_again():
    c = team(robot1_at=16.0, robot2_north=160)      # more of robot2's path than the time budget of Eq. 3 allows
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak), 2.0)
    position, t = np.array([16.0, 0.0, 0.4]), 2.0
    while c.active and t < 300.0:
        t += 0.5
        c.on_pose('robot1', position)
        waypoint = c.tick(t).get('robot1')
        if waypoint is not None:
            gap = waypoint - position
            if np.linalg.norm(gap[:2]) > 1e-9:
                position[:2] += gap[:2] / np.linalg.norm(gap[:2]) * min(0.5, np.linalg.norm(gap[:2]))
    assert not c.active and not c.busy
    invalid = [e for e in c.events if e['event'] == 'invalid_overlap'][0]
    assert invalid['reason'] == 'verification_gain_below_threshold'
    assert ('robot1', 'robot2') not in c.transforms
    # The same overlap again is removed; another place is a new candidate.
    assert c.on_sequence(weak, t + 1)[1] == 'removed_overlap'
    assert c.on_registration(registration(weak), t + 2) == ('demote', 'no_matched_sequence')
    elsewhere = MatchedSequence('robot1', 'robot2', [(40 + i, 120 + i) for i in range(6)], 6, D)
    assert c.on_sequence(elsewhere, t + 3)[0]


def test_one_active_merge_per_robot():
    c = team(robot1_at=30.0)
    for i in range(20):
        c.on_keyframe('robot3', 200 + i, [30.0 + i, 5.0, 0.4])
    c.on_pose('robot3', [49.0, 5.0, 0.4])
    first = sequence(6)
    c.on_sequence(first, 1.0)
    c.on_registration(registration(first), 2.0)
    assert c.busy == {'robot1': ('robot1', 'robot2')}
    # robot1 is nearer to its overlap with robot3 (2 m) than robot3 (19 m), but it is busy.
    second = MatchedSequence('robot1', 'robot3', [(30 + i, 200 + i) for i in range(6)], 6, D)
    c.on_sequence(second, 3.0)
    c.on_registration(Registration(2, 'robot1', 'robot3', 35, 205, True, pose(0.0, 0.0, 0.0)), 4.0)
    assert c.active[('robot1', 'robot3')].agent == 'robot3'
    assert set(c.tick(5.0)) == {'robot1', 'robot3'}


def test_candidate_waits_when_no_agent_is_free():
    c = team(params=CoordinatorParams(active_robots=('robot3',)))
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    assert c.on_registration(registration(weak), 2.0)[0] == 'demote'
    assert not c.active and 'active_merge_waiting' in names(c)


def test_merged_robots_form_one_submap():
    c = team()
    c.on_pair_merged('robot1', 'robot2')
    c.on_pair_merged('robot3', 'robot2')
    assert c.on_sequence(MatchedSequence('robot1', 'robot3', [(i, i) for i in range(9)], 9, D), 1.0)[1] == 'same_submap'
    assert c.status()['merged'] == [['robot1', 'robot2'], ['robot2', 'robot3']]


def test_the_registration_is_judged_by_the_sequence_it_was_requested_for():
    c = team()
    strong, weak = sequence(40, selection_id=1), sequence(6, first=0, selection_id=2)
    c.on_sequence(strong, 1.0)
    c.on_sequence(weak, 2.0)          # newer, but the registration below belongs to the first
    assert c.on_registration(registration(strong), 3.0)[0] == 'forward'


def test_origin_reset_forgets_the_robot():
    c = team()
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak), 2.0)
    c.on_origin_reset('robot2', 3.0)
    assert not c.active and not c.busy and not c.transforms and len(c.track('robot2')) == 0
    assert len(c.track('robot1')) == 61
    # An origin reset is not an invalid overlap.
    assert ('robot1', 'robot2') not in c.removed


def test_team_map_lock_ends_every_active_merge():
    c = team()
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak), 2.0)
    c.on_locked(3.0)
    assert not c.active and c.tick(4.0) == {}
    assert c.on_sequence(sequence(40), 5.0)[1] == 'same_submap'


def test_status_reports_the_active_merge():
    c = team()
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak), 2.0)
    c.tick(3.0)
    status = c.status()['active'][0]
    assert status['agent'] == 'robot1' and status['state'] == 'BACK_TO_OVERLAP'
    assert status['w'] == pytest.approx(inner_connection(D, 6, CONN)) and status['gain'] is None


def test_keyframes_arrive_in_order_and_history_is_bounded():
    c = Coordinator(['robot1', 'robot2'], params=CoordinatorParams(max_keyframes=5))
    for i in [0, 1, 1, 0, 2, 3, 4, 5, 6]:
        c.on_keyframe('robot1', i, [float(i), 0, 0])
    assert c.track('robot1').ids.tolist() == [2, 3, 4, 5, 6]


def test_new_matches_along_the_followed_key_poses_extend_the_active_overlap():
    c = team(robot1_at=16.0)
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak), 2.0)
    merge = c.active[('robot1', 'robot2')]
    # robot1 follows robot2 north of the overlap: new keyframes of robot1 match robot2's later ones.
    north = transform_points(T12, c.track('robot2').positions[6:20])
    for i, p in enumerate(north):
        c.on_keyframe('robot1', 300 + i, [p[0] + 0.5, p[1], 0.4])
    follow = MatchedSequence('robot1', 'robot2', [(300 + i, 106 + i) for i in range(14)], 14, D)
    c.on_sequence(follow, 3.0)
    # The overlap verified so far: the 6 key poses matched first and the 14 matched while following.
    assert merge.length == 20 and 300 in merge.own_overlap and 119 in merge.other_overlap
    # Eq. 1 sums the descriptor distance over the overlap's frames: here the two sequences' sums
    assert merge.w == pytest.approx(inner_connection(2 * D, 20, CONN))
    # The same key poses matched again do not make the overlap longer.
    c.on_sequence(follow, 3.5)
    assert merge.length == 20
    # Matches somewhere else are another candidate, not this overlap.
    far = MatchedSequence('robot1', 'robot2', [(50 + i, 106 + i) for i in range(30)], 30, D)
    c.on_sequence(far, 4.0)
    assert merge.length == 20


def test_keyframes_closer_than_the_spacing_do_not_lengthen_the_overlap():
    c = team(robot1_at=16.0)
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak), 2.0)
    merge = c.active[('robot1', 'robot2')]
    # robot1 stands in the overlap: many keyframes at one place, matched to the same key poses.
    for i in range(10):
        c.on_keyframe('robot1', 400 + i, [12.0 + 0.01 * i, 0.0, 0.4])
    again = MatchedSequence('robot1', 'robot2', [(400 + i, 100 + i % 6) for i in range(10)], 10, D)
    c.on_sequence(again, 3.0)
    # (the descriptor distance: the mean per matched keyframe of both sequences, over these 10)
    assert merge.length == 10 and merge.w == pytest.approx(inner_connection(2 * D / 16 * 10, 10, CONN))
    # ... which is the length the selection reported, not more: 6 distinct places on either side.
    c.on_sequence(again, 3.5)
    assert merge.length == 10


def test_a_registration_of_another_place_does_not_move_the_targets_of_an_active_merge():
    c = team(params=CoordinatorParams(require_accepted_transform=False), robot1_at=16.0)
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak, accepted=False), 2.0)
    merge = c.active[('robot1', 'robot2')]
    assert np.allclose(merge.T, T12)
    far = MatchedSequence('robot1', 'robot2', [(50 + i, 106 + i) for i in range(5)], 5, D, selection_id=2)
    c.on_sequence(far, 3.0)
    wrong = pose(-30.0, 12.0, 2.0)
    c.on_registration(registration(far, accepted=False, T=wrong, request_id=2), 4.0)
    assert np.allclose(merge.T, T12) and np.allclose(c.transforms[('robot1', 'robot2')], T12)
    # A registration of the overlap itself does.
    better = pose(4.2, -7.1, 1.1)
    c.on_registration(registration(weak, accepted=False, T=better, request_id=3), 5.0)
    assert np.allclose(merge.T, better)


def test_a_sequence_of_another_place_waits_for_its_own_registration():
    # No robot may be the agent here, so a start shows as 'active_merge_waiting'.
    c = team(params=CoordinatorParams(require_accepted_transform=False, active_robots=()))
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak, accepted=False), 2.0)
    assert names(c).count('active_merge_waiting') == 1 and ('robot1', 'robot2') in c.transforms
    far = MatchedSequence('robot1', 'robot2', [(50 + i, 106 + i) for i in range(6)], 6, D, selection_id=2)
    c.on_sequence(far, 3.0)                      # 35 m and more from where the rough transform puts it
    assert names(c).count('active_merge_waiting') == 1
    c.on_sequence(sequence(5, first=1, selection_id=3), 4.0)   # the same place again
    assert names(c).count('active_merge_waiting') == 2


def test_a_verified_overlap_is_merged_by_the_next_accepted_registration():
    c = team(params=CoordinatorParams(require_accepted_transform=False), robot1_at=16.0)
    weak = sequence(6)
    c.on_sequence(weak, 1.0)
    c.on_registration(registration(weak, accepted=False), 2.0)
    merge = c.active[('robot1', 'robot2')]
    for i, p in enumerate(transform_points(T12, c.track('robot2').positions[6:30])):
        c.on_keyframe('robot1', 300 + i, [p[0] + 0.5, p[1], 0.4])
    c.tick(3.0)                                                   # ACTIVE_MERGE
    follow = MatchedSequence('robot1', 'robot2', [(300 + i, 106 + i) for i in range(24)], 24, D, selection_id=2)
    c.on_sequence(follow, 4.0)
    assert merge.merge_ready
    # Every registration fails the pipeline's checks until the verification gain has fallen below its threshold.
    assert c.on_registration(registration(follow, accepted=False, request_id=2), 5.0) == ('forward', 'registration_rejected')
    c.tick(3.0 + CONN.gain_budget_s * 1.5 + 1.0)
    assert not c.active and not c.removed
    assert 'overlap_verified_not_merged' in names(c) and 'invalid_overlap' not in names(c)
    # The same overlap seen again, weakly: no second verification, and its accepted registration is merged.
    again = MatchedSequence('robot1', 'robot2', [(300 + i, 106 + i) for i in range(4)], 4, D, selection_id=3)
    assert c.on_sequence(again, 400.0)[0]
    assert not c.active
    # A rejected registration of it with a transform does not start a second verification either
    # (pair test mupnF: the agent was sent back to the same overlap 0.6 s after the time limit).
    assert c.on_registration(registration(again, accepted=False, request_id=5), 400.5) == ('forward', 'registration_rejected')
    assert not c.active
    # Keyframes made later on the verified overlap (other ids, the same place under the transform the
    # verification ended with) do not start a verification either (pair test mupnH, t=610).
    for i, q in enumerate(transform_points(T12, c.track('robot2').positions[20:26])):
        c.on_keyframe('robot1', 500 + i, [q[0] + 0.5, q[1], 0.4])
    later = MatchedSequence('robot1', 'robot2', [(500 + i, 120 + i) for i in range(6)], 6, D, selection_id=6)
    c.on_sequence(later, 400.6)
    assert c.on_registration(registration(later, accepted=False, request_id=6), 400.7) == ('forward', 'registration_rejected')
    assert not c.active
    assert c.on_registration(registration(again, request_id=3), 401.0) == ('forward', 'inner_connection_reached')
    # Another place still has to be verified.
    far = MatchedSequence('robot1', 'robot2', [(50 + i, 126 + i) for i in range(4)], 4, D, selection_id=4)
    c.on_sequence(far, 402.0)
    assert c.on_registration(registration(far, request_id=4), 403.0) == ('demote', 'inner_connection_below_threshold')
