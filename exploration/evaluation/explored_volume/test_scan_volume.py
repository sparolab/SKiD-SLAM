"""Tests of scan_volume.py on synthetic runs (python3 -m pytest -p no:cacheprovider test_scan_volume.py)."""
import json, math, os, struct, sys
import numpy as np
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import scan_volume as S  # noqa: E402


def rz(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def write_run(d, robot, frames, lever=(0.0, 0.0, 0.0), map_yaw=0.0, map_t=(0.0, 0.0, 0.0), truncate=False):
    """frames: (stamp, body x, y, z, yaw deg, sensor-frame points). The LIO map is the world turned by map_yaw and
    moved by map_t; the keyframe pose is the sensor's (body + R_body lever) in that map."""
    os.makedirs(os.path.join(d, 'keyframes'), exist_ok=True)
    Rm = rz(math.radians(map_yaw)).T; tm = -Rm @ np.array(map_t)            # world -> map
    out, gt = b'', []
    for i, (stamp, x, y, z, yaw, pts) in enumerate(frames):
        Rb = rz(math.radians(yaw)); sensor = np.array([x, y, z]) + Rb @ np.array(lever)
        T = np.eye(4); T[:3, :3] = Rm @ Rb; T[:3, 3] = Rm @ sensor + tm
        P = np.asarray(pts, np.float32).reshape(-1, 3)
        out += b'KFD1' + struct.pack('<QdQ', i, stamp, 0) + T.astype('<f8').tobytes() + np.eye(4).astype('<f8').tobytes()
        out += struct.pack('<I', 0) + struct.pack('<I', len(P)) + P.astype('<f4').tobytes()
        gt.append({'t': stamp, 'gt': {robot: [x, y, z, 0.0, 0.0, yaw]}})
    if truncate:
        out += b'KFD1' + struct.pack('<Q', 99)
    open(os.path.join(d, 'keyframes', robot + '.kfdump'), 'wb').write(out)
    with open(os.path.join(d, 'gt_lio_diag.jsonl'), 'a') as f:
        for g in gt:
            f.write(json.dumps(g) + '\n')


SQUARE = [(1.0, 0, 0, 1, 0), (2.0, 4, 0, 1, 90), (3.0, 4, 4, 1, 180), (4.0, 0, 4, 1, 270)]


def test_records_and_a_truncated_tail(tmp_path):
    write_run(str(tmp_path), 'robot1', [f + ([[1, 0, 0]],) for f in SQUARE], truncate=True)
    ks = list(S.kf_records(str(tmp_path / 'keyframes' / 'robot1.kfdump')))
    assert [k['stamp'] for k in ks] == [1.0, 2.0, 3.0, 4.0] and ks[0]['P'].shape == (1, 3)


def test_sensor_fit_recovers_the_lever_arm_and_the_map_frame(tmp_path):
    # a walk with turns that are not symmetric (on a square walked with the heading along the sides a rigid fit
    # absorbs a forward lever arm); with level poses only the horizontal lever arm is observable (z goes into t)
    rng = np.random.default_rng(3)
    walk = [(1.0 + i, float(x), float(y), 1.0, float(yaw), [[1, 0, 0]])
            for i, (x, y, yaw) in enumerate(zip(rng.uniform(-10, 10, 12), rng.uniform(-10, 10, 12),
                                                rng.uniform(-180, 180, 12)))]
    write_run(str(tmp_path), 'robot2', walk, lever=(0.25, 0.0, 0.0), map_yaw=30.0, map_t=(5.0, -2.0, 0.3))
    ks = list(S.kf_records(str(tmp_path / 'keyframes' / 'robot2.kfdump')))
    tr = S.gt_tracks(str(tmp_path))['robot2']
    _, _, o, fs = S.fit(ks, tr, 'sensor')
    _, _, _, fb = S.fit(ks, tr, 'body')
    assert np.allclose(o, [0.25, 0.0, 0.0], atol=1e-3) and fs['rms_m'] < 1e-3
    assert fb['rms_m'] > 0.05                       # body positions leave the lever arm as residual


def test_one_ray_surface_and_free_cells(tmp_path):
    frames = [f + ([[10.25, 0.25, 0.25]] if i == 0 else [],) for i, f in enumerate(SQUARE)]
    write_run(str(tmp_path), 'robot1', frames)
    res, _ = S.evaluate(str(tmp_path), [1.5], 'sensor', 130.0)
    surf, known = res['robot1'][1.5]
    assert len(surf) == 1                           # one return: one voxel
    # free voxels from the sensor (0, 0, 1) to 0.5 m short of the return, 0.5 m voxels along x: 20 in all, plus
    # the voxel the ray starts in when it crosses z / y boundaries: at least 20, at most 24
    assert 20 <= len(known) <= 24 and set(surf) <= set(known)


def test_range_cap_turns_a_far_return_into_a_free_ray(tmp_path):
    frames = [f + ([[50.25, 0.25, 0.25]] if i == 0 else [],) for i, f in enumerate(SQUARE)]
    write_run(str(tmp_path), 'robot1', frames)
    res, _ = S.evaluate(str(tmp_path), [1.5], 'sensor', 30.0)
    surf, known = res['robot1'][1.5]
    assert len(surf) == 0 and 60 <= len(known) <= 64          # 30 m of free ray, no surface
    res, _ = S.evaluate(str(tmp_path), [1.5], 'sensor', None)  # robot1's own cap (OS1 130 m)
    assert len(res['robot1'][1.5][0]) == 1


def test_campus_box_and_cumulative_times_and_team_union(tmp_path):
    out = [[0.25, 0.25, 100.25]]                    # z 101 m: above the campus box
    write_run(str(tmp_path), 'robot1', [f + ([[2.25, 0.25, 0.25]] + out,) for f in SQUARE])
    write_run(str(tmp_path), 'robot3', [f + ([[2.25, 0.25, 0.25]],) for f in SQUARE])
    res, _ = S.evaluate(str(tmp_path), [1.5, 10.0], 'sensor', 130.0)
    s1, s10 = res['robot1'][1.5][0], res['robot1'][10.0][0]
    assert len(s1) == 1 and len(s10) == 4           # cumulative; the voxel above the box never counts
    team = S.team_counts(res, 10.0)
    assert team[0] == 4                             # both robots saw the same four voxels: the union is four


def test_range_caps_per_sensor():
    assert S.cap_for('robot1', None) == 130.0 and S.cap_for('robot2', None) == 200.0
    assert S.cap_for('robot3', {'robot3': 60.0}) == 60.0 and S.cap_for('robot2', 30) == 30.0


def test_a_fourth_robot_is_read_from_the_run(tmp_path):
    d = str(tmp_path)
    assert S.team(d) == (['robot1', 'robot2', 'robot3'], S.RANGE)          # no profile file: the three robots
    profile = tmp_path / 'scene_profile_env.txt'
    profile.write_text('SKID_ROBOT_COUNT=4\nSKID_R4_LIDAR=os1\n')
    robots, caps = S.team(d)
    assert robots == ['robot1', 'robot2', 'robot3', 'robot4'] and caps['robot4'] == 130.0
    for r in ('robot1', 'robot4'):
        write_run(d, r, [f + ([[5.0, 0, 0]],) for f in SQUARE])
    out, _ = S.evaluate(d, [10.0], 'body')
    assert sorted(out) == ['robot1', 'robot4']
    profile.write_text('SKID_ROBOT_COUNT=4\n')                            # its LiDAR unknown: no guess
    try:
        S.team(d)
        assert False
    except ValueError as error:
        assert 'SKID_R4_LIDAR' in str(error)
