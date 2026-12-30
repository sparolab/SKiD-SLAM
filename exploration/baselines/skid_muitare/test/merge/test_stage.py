"""The merge stage on the server without ROS: two robots in one corridor world, each in its own frame; the test
answers the scan requests and plays the registration (it knows the true transform)."""
import numpy as np

from skid_muitare.merge import wire
from skid_muitare.merge.stage import MIN_RANGE_M, Stage, joined, voxel
from skid_muitare.merge.trajectory import invert

from test_sequence import WORLD, observe

T_AB = np.eye(4)                                   # map of A <- map of B: turned by 0.4 rad, shifted
T_AB[:2, :2] = [[np.cos(0.4), -np.sin(0.4)], [np.sin(0.4), np.cos(0.4)]]
T_AB[:3, 3] = [30.0, -8.0, 0.5]


def pose(place, robot):
    """Sensor pose at a place of the corridor (1 m per place along x of A's map), in the robot's own map."""
    X = np.eye(4)
    X[0, 3] = float(place)
    return X if robot == 'robot1' else invert(T_AB) @ X


def drive(stage, robot, places, seed, first_id=1):
    d = observe(np.asarray(places), WORLD, seed)
    for i, place in enumerate(places):
        stage.on_keyframe(robot, first_id + i, pose(place, robot), d[i])
    stage.on_pose(robot, pose(places[-1], robot)[:3, 3])


def answer(stage, ask, places):
    """Every asked scan: 300 points around the sensor, in its frame."""
    rng = np.random.RandomState(3)
    for robot, k in ask:
        stage.on_scan(robot, k, rng.uniform(-20, 20, (300, 3)))


def true_anchor_transform(stage, job):
    a, b = job['pair']
    return invert(stage.poses[a][job['anchor'][0]]) @ T_AB @ stage.poses[b][job['anchor'][1]]


def test_a_long_overlap_merges_with_the_registration_in_the_two_map_frames():
    stage = Stage(['robot1', 'robot2'])
    a_places = list(range(0, 150))
    b_places = list(range(500, 520)) + list(range(20, 140))
    drive(stage, 'robot1', a_places, 1)
    drive(stage, 'robot2', b_places, 2)
    ask, ready = stage.step(100.0)
    assert ready == [] and 1 <= len(ask) <= 20
    assert {r for r, _ in ask} == {'robot1', 'robot2'}
    assert stage.step(101.0) == ([], [])                       # the scans are not here yet, and no second selection
    answer(stage, ask, None)
    ask2, ready = stage.step(102.0)
    assert ask2 == [] and len(ready) == 1
    job = ready[0]
    assert job['missing'] == 0 and len(job['target']) >= 200 and len(job['source']) >= 200
    assert 0 < job['target_far'] <= len(job['target'])
    merged = stage.on_registered(job, True, true_anchor_transform(stage, job), 103.0, {'share': 0.5})
    assert merged is not None and merged[:2] == ('robot1', 'robot2')
    assert np.allclose(merged[2], T_AB, atol=1e-9)             # map of robot1 <- map of robot2
    events = [r['event'] for r in stage.drain()]
    assert events.count('selection') == 1 and 'registration' in events and 'submap_merge' in events
    assert stage.step(200.0) == ([], [])                       # one sub-map: nothing more is selected
    assert stage.active(200.0) == {}


def test_a_short_overlap_starts_active_merge_with_the_rough_transform():
    stage = Stage(['robot1', 'robot2'])
    drive(stage, 'robot1', list(range(0, 150)), 1)
    drive(stage, 'robot2', list(range(500, 540)) + list(range(60, 85)), 2)
    ask, _ = stage.step(100.0)
    assert ask, 'no sequence was selected for a 25 m overlap'
    answer(stage, ask, None)
    _, ready = stage.step(101.0)
    job = ready[0]
    assert stage.on_registered(job, True, true_anchor_transform(stage, job), 102.0) is None    # w below the threshold
    waypoints = stage.active(102.5)
    assert list(waypoints) == ['robot2']                       # robot2 stands at the overlap's end: it is the nearer one
    events = {r['event']: r for r in stage.drain()}
    assert events['registration']['action'] == 'demote'
    assert events['registration']['reason'] == 'inner_connection_below_threshold'
    assert 'active_merge_assigned' in events and events['active_merge_assigned']['agent'] == 'robot2'
    assert stage.merges == {}


def test_a_rejected_registration_changes_nothing_and_missing_scans_time_out():
    stage = Stage(['robot1', 'robot2'])
    drive(stage, 'robot1', list(range(0, 150)), 1)
    drive(stage, 'robot2', list(range(500, 520)) + list(range(20, 140)), 2)
    ask, _ = stage.step(100.0)
    for robot, k in ask[:-1]:
        stage.on_scan(robot, k, np.random.RandomState(1).uniform(-20, 20, (300, 3)))
    assert stage.step(110.0)[1] == []                          # one scan is still on its way
    _, ready = stage.step(116.0)                               # ... and is given up after 15 s
    assert len(ready) == 1 and ready[0]['missing'] == 1
    assert stage.on_registered(ready[0], False, None, 117.0) is None
    assert stage.merges == {} and stage.active(118.0) == {}
    record = [r for r in stage.drain() if r['event'] == 'registration'][0]
    assert (record['accepted'], record['action'], record['reason']) == (False, 'forward', 'registration_rejected')
    assert stage.step(125.0) == ([], [])                       # the same selection is not registered again


def test_scans_are_joined_in_the_anchor_keyframe_with_the_far_points_first():
    poses = {1: pose(10, 'robot1'), 2: pose(12, 'robot1')}
    scans = {1: np.array([[5.0, 0, 0], [1.0, 0, 0]]), 2: np.array([[0.0, 4.0, 0]]), 3: None}
    poses[3] = pose(14, 'robot1')
    points, far = joined(scans, poses, 2)
    assert far == 2 and len(points) == 3
    assert np.allclose(points[:2], [[3.0, 0, 0], [0.0, 4.0, 0]])        # at least MIN_RANGE_M from their own sensor
    assert np.allclose(points[2], [-1.0, 0, 0]) and MIN_RANGE_M == 3.0
    assert len(voxel(np.array([[0.1, 0.1, 0.1], [0.2, 0.2, 0.2], [0.6, 0.1, 0.1]]), 0.5)) == 2


def test_link_records_as_the_robots_write_them():
    T = pose(7, 'robot2')
    d = np.linspace(0, 1, 40, dtype=np.float32)
    for arrival in (None, -55.0):
        k = wire.keyframe(wire.encode_keyframe('robot2', 12, 34.5, T, d, payload=b'\x0c\x01\x02', arrival=arrival))
        assert (k['robot'], k['id'], k['stamp'], k['frame']) == ('robot2', 12, 34.5, 'map')
        assert np.allclose(k['T'], T) and np.allclose(k['descriptor'], d)
    assert len(wire.keyframe(wire.encode_keyframe('robot2', 12, 34.5, T, []))['descriptor']) == 0
    assert wire.scan_request(7) == b'Q\x01' + (7).to_bytes(8, 'little')
    points = np.arange(12, dtype=np.float32).reshape(4, 3)
    ident, got = wire.scan_response(wire.encode_scan_response(9, points))
    assert ident == 9 and np.allclose(got, points)
    assert wire.scan_response(wire.encode_scan_response(9, None)) == (9, None)
    for bad in (b'', b'K', b'S\x01\x00', wire.scan_request(1)):
        try:
            wire.keyframe(bad)
            assert False
        except wire.NotThisRecord:
            pass
