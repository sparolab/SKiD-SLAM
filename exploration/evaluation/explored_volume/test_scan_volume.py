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
    if not os.path.exists(os.path.join(d, 'scene_profile_env.txt')):
        open(os.path.join(d, 'scene_profile_env.txt'), 'w').write('SKID_SCENE=campus\n')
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
    profile.write_text('SKID_SCENE=campus\nSKID_ROBOT_COUNT=4\nSKID_R4_LIDAR=os1\n')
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


MAPS = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'envs', 'hercules', 'ros1', 'maps')


def raises(call, words):
    try:
        call()
    except ValueError as error:
        assert words in str(error), error
        return
    assert False, 'no error'


def counted(run, points):
    keys = S.pack(np.floor(np.array(points, float) / S.VOX).astype(np.int64))
    left = set(S.in_space(keys, S.space(run)))
    return [k in left for k in keys]


def of_scene(d, scene, reference=None, simulator_map=None, log=True):
    d.mkdir()
    (d / 'scene_profile_env.txt').write_text('SKID_REFERENCE_SCENE=%s\nSKID_SCENE=%s\n' % (reference or scene, scene))
    if simulator_map:
        (d / 'map.json').write_text(open(os.path.join(MAPS, simulator_map + '.json')).read())
        if log:
            (d / 'launch.log').write_text('[INFO] [1.0]: simulator vehicles: ' + json.dumps(
                {v: {'lidar': {'range_m': m}} for v, m in (('Husky1', 60.0), ('Go2', 50.0), ('Drone1', 40.0))}) + '\n')
    return str(d)


def test_the_campus_box_is_the_one_of_the_earlier_results(tmp_path):
    lo, hi, outline = S.space(of_scene(tmp_path / 'a', 'campus'))
    assert list(lo) == [-219.13, -181.31, -19.86] and list(hi) == [131.91, 162.90, 45.13] and outline is None


def test_the_mine_counts_where_the_anymal_starts(tmp_path):
    mine = of_scene(tmp_path / 'a', 'mine')
    assert counted(mine, [[140.2, 3.2, 1.2], [149.7, 3.2, 1.2], [150.7, 3.2, 1.2], [140.2, 10.2, 1.2], [140.2, 11.2, 1.2]]) == [True, True, False, True, False]


def test_x_and_y_of_the_meshes_are_those_of_the_frame_check():
    import yaml
    places = yaml.safe_load(open(os.path.join(os.path.dirname(MAPS), '..', '..', '..', 'baselines', 'skid_mtare', 'config', 'places.yaml')))['places']
    for scene, (lo, hi) in S.MESH.items():
        assert np.allclose(lo[:2] + hi[:2], places[scene], atol=0.011), scene


def test_town_ends_at_its_walls_and_its_highest_house(tmp_path):
    town = of_scene(tmp_path / 'a', 'hercules_town', 'campus', 'town')           # the profile names the campus as the reference
    assert counted(town, [[0.2, 0.2, -1.3], [0.2, 0.2, -1.8], [100.2, 0.2, 1.2], [100.7, 0.2, 1.2], [0.2, 0.2, 13.8], [0.2, 0.2, 14.3]]) == [
        True, False, True, False, True, False]


def test_city_ends_at_its_border_with_the_dents(tmp_path):
    import yaml
    city = of_scene(tmp_path / 'a', 'hercules_city', 'campus', 'city')
    area = np.array(yaml.safe_load(open(S.FENCE_CITY))['fence_area'])
    square = np.array([[0, 0], [10, 0], [10, 10], [5, 4], [0, 10.0]])             # a dent from above
    assert list(S.near(np.array([[1, 1], [5, 3], [5, 4.3], [5, 6], [10.4, 5], [10.6, 5], [-0.6, 0]]), square)) == [True, True, True, False, True, False, False]
    lo, hi, _ = S.space(city)
    assert np.allclose(lo[:2], area.min(0) - 0.5) and np.allclose([lo[2], hi[2]], [-1.6, 70.5])
    assert counted(city, [[-215.3, 79.7, 1.2], [-215.3, 79.7, 69.7], [-250.3, 79.7, 1.2]]) == [True, True, False]


def test_an_unknown_scene_is_refused(tmp_path):
    raises(lambda: S.space(of_scene(tmp_path / 'a', 'forest')), 'forest')
    raises(lambda: S.space(of_scene(tmp_path / 'b', 'hercules_wiring', 'campus', 'wiring')), 'hercules_wiring')
    raises(lambda: S.space(of_scene(tmp_path / 'c', 'hercules_town', 'campus', 'city')), 'map.json is city')
    (tmp_path / 'd').mkdir()
    raises(lambda: S.space(str(tmp_path / 'd')), '--scene')
    assert S.space(str(tmp_path / 'd'), 'campus')[2] is None


def test_hercules_ranges_come_from_the_record(tmp_path):
    town = of_scene(tmp_path / 'a', 'hercules_town', 'campus', 'town')
    assert S.team(town) == (['robot1', 'robot2', 'robot3'], {'robot1': 60.0, 'robot2': 50.0, 'robot3': 40.0})
    bare = of_scene(tmp_path / 'b', 'hercules_town', 'campus', 'town', log=False)
    raises(lambda: S.team(bare), 'launch.log')
    write_run(bare, 'robot1', [f + ([[5.0, 0, 0]],) for f in SQUARE])
    assert list(S.evaluate(bare, [10.0], 'body', 30.0)[0]) == ['robot1']           # a given range needs no record


def test_a_run_without_keyframes_gives_no_zero(tmp_path):
    import subprocess
    d = of_scene(tmp_path / 'a', 'campus')
    open(os.path.join(d, 'gt_lio_diag.jsonl'), 'w').write('{"t": 1.0, "gt": {"robot1": [0, 0, 1, 0, 0, 0]}}\n')
    done = subprocess.run([sys.executable, S.__file__, d], capture_output=True, text=True)
    assert done.returncode == 1 and done.stdout == '' and 'nothing to count' in done.stderr


def test_the_floor_of_a_high_sensor_counts(tmp_path):
    """a sensor 0.45 m over a body that stays level: the fit puts it at the body's height, its floor 0.45 m too low"""
    rng = np.random.default_rng(5)
    walk = [(1.0 + i, float(x), float(y), 0.12, float(yaw), [[1.0, 0.0, -0.57 - 0.05], [1.0, 0.0, -0.57]]) for i, (x, y, yaw) in
            enumerate(zip(rng.uniform(-10, 10, 12), rng.uniform(-10, 10, 12), rng.uniform(-180, 180, 12)))]
    d = of_scene(tmp_path / 'a', 'hercules_town', 'campus', 'town')
    write_run(d, 'robot1', walk, lever=(0.0, 0.0, 0.45))
    surf = S.evaluate(d, [20.0])[0]['robot1'][20.0][0]
    low = ((surf & ((1 << 21) - 1)) - (1 << 20) + 0.5) * S.VOX
    assert len(surf) >= 12 and low.min() < -0.5             # floor voxels wholly below the ground are there
