#!/usr/bin/env python3
"""scan_volume.py: explored volume "E" of a run from the recorded scans only (python3 + numpy; no planner map).

  scan_volume.py RUN_DIR [--times 300 600 900] [--range-m [R | robotN=M ...]] [--fit sensor|body] [--out CSV]
  scan_volume.py --reproduce-c RUN_DIR      C, the volume of another framework's metrics.py (--metrics-dir), computed
                                            here and by that module

Inputs, the same for every planner:
  <run>/keyframes/<robot>.kfdump   official_keyframe_adapter.cpp, record "KFD1": stamp, the keyframe's LIO sensor
                                   pose T in the robot's own map, the scan points (0.5 m voxelised) in the sensor
                                   frame; about 1 keyframe per s
  <run>/gt_lio_diag.jsonl          "gt": robot -> [x, y, z, roll, pitch, yaw (deg)], 2 Hz (robot3 from t = 8 s)

Placement: one rigid world <- map fit per robot (Kabsch, no scale) of the keyframe sensor positions to GT:
  --fit sensor (E)  GT sensor positions = GT body position + R_body o; the lever arm o (body frame) is solved with
                    the fit by least squares (alternating, 20 iterations). It comes out as the URDF mount (ANYmal
                    0.25 m ahead); o and the residuals are reported.
  --fit body        GT body positions (as in C).
Each keyframe is cast from its placed sensor origin into one world grid of 0.5 m voxels (the scans are stored
voxelised at 0.5 m: nothing finer is recorded), keys floor(p / 0.5). A voxel counts if its centre lies in the space
of the scene (space()), the same for every method. The scene is the run's own (scene_profile_env.txt) or --scene; an unknown one is refused.
  campus                 the bounds of campus.dae in the world: x [-219.13, 131.91], y [-181.31, 162.90], z [-19.86, 45.13]
  indoor, tunnel, mine   the bounds of the scene's mesh in the world, widened by 0.5 m on every side, downward by 1.5 m
  hercules_town          inside the outer walls (bounds of the run's map.json), widened by 0.5 m so that the walls count
  hercules_city          inside the border (fence_area of envs/hercules/ros1/config/fence_city.yaml) or at most 0.5 m outside it
  height in the last two: from 1.5 m below the ground to 0.5 m above the highest box of the run's map.json
  1.5 m downward: on level ground the fit below cannot see how high a sensor sits over its robot's body (o has no height there), so all a
  robot saw lies too low by that height, up to 0.5 m (Scout, Husky). With 0.5 m their floor fell out. Nothing real lies below the ground.
  E_surf   voxels holding a return within the range cap of the sensor
  E_known  E_surf plus the voxels a ray passes: samples every 0.25 m (half a voxel) from the origin to 0.5 m short
           of the return; a return beyond the cap is a free ray up to the cap and no surface
  m^3 = count x 0.125, per robot and as the team union, cumulative from sim 0 to each time (keyframes stamp <= t).
Range cap: by default each sensor's own simulated max range (RANGE below, from the URDF; with HERCULES what the simulator
reported to the bridge, launch.log); --range-m for the
sensitivity (30 / 60 / 130 m).
Not recorded, hence not counted: rays without a return (sky, beyond max range) and the scans between
keyframes."""
import argparse, csv, json, math, os, re, struct, sys
import numpy as np

VOX, STEP = 0.5, 0.25
MARGIN = 0.5                                     # one voxel: the walls that bound a place lie on its edge
BELOW = 1.5                                      # downward: a voxel, and what the placement sets the floor too low (docstring)
CAMPUS = [-219.13, -181.31, -19.86], [131.91, 162.90, 45.13]
# Bounds of all vertices a face of the scene's mesh uses, at the pose its world file gives it (envs/gazebo/ros1/worlds/
# <scene>_fixed_anchor_three.world), rounded outward to 0.01 m. x and y are those of baselines/skid_mtare/config/places.yaml.
MESH = {'indoor': ([-2.06, -29.18, -0.11], [127.64, 70.11, 3.80]),
        'tunnel': ([-22.01, -234.75, -0.54], [230.33, 92.51, 2.82]),
        'mine': ([-32.85, -73.69, -1.61], [149.51, 9.90, 15.32])}
FENCE_CITY = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'envs', 'hercules', 'ros1', 'config', 'fence_city.yaml')
VEHICLE = {'robot1': 'Husky1', 'robot2': 'Go2', 'robot3': 'Drone1'}   # names in the HERCULES simulator
ROBOTS = ('robot1', 'robot2', 'robot3')


# Each robot's LiDAR max range in the simulation (skid_hardware/urdf): robot1 Scout OS1-64, max_range 130 m
# (ouster_os1_64_sim.urdf.xacro:4); robot2 ANYmal C Livox Avia (anymal_c.launch lidar_type avia), max_range 200 m
# (livox_sim.urdf.xacro:9); robot3 drone 2 x Mid-360, max_range 200 m (drone.urdf.xacro:99, 108). Another
# platform or LiDAR needs its own entry (--range-m robotN=M).
RANGE = {'robot1': 130.0, 'robot2': 200.0, 'robot3': 200.0}
LIDAR_RANGE = {'os1': 130.0, 'avia': 200.0, 'mid360': 200.0}   # the same URDF values by LiDAR


def profile(run):
    path = os.path.join(run, 'scene_profile_env.txt')
    return dict(l.rstrip('\n').split('=', 1) for l in open(path) if '=' in l) if os.path.exists(path) else {}


def scene_of(run):
    """The scene of a run. With HERCULES the profile's SKID_REFERENCE_SCENE is campus (its settings start from there): SKID_SCENE decides."""
    env = profile(run)
    scene = env.get('SKID_SCENE') or env.get('SKID_REFERENCE_SCENE')
    if not scene:
        raise ValueError('%s: no scene in scene_profile_env.txt; name it with --scene' % run)
    return scene


def top(box):
    """height of the highest corner of a box of map.json"""
    p, r = (math.radians(box.get(k, 0.0)) for k in ('pitch_deg', 'roll_deg')); x, y, z = box['size']
    return box['center'][2] + (x * abs(math.sin(p)) + abs(math.cos(p)) * (y * abs(math.sin(r)) + z * abs(math.cos(r)))) / 2


def space(run, scene=None):
    """(lower corner, upper corner, outline or None) of what counts in the run's scene; an outline bounds x and y instead of the corners"""
    scene = scene or scene_of(run)
    if scene == 'campus':
        return np.array(CAMPUS[0]), np.array(CAMPUS[1]), None
    if scene in MESH:
        return np.array(MESH[scene][0]) - [MARGIN, MARGIN, BELOW], np.array(MESH[scene][1]) + MARGIN, None
    if scene not in ('hercules_town', 'hercules_city'):
        raise ValueError('%s: the space of the scene %s is not known here' % (run, scene))
    m = json.load(open(os.path.join(run, 'map.json')))
    if 'hercules_' + m['name'] != scene:
        raise ValueError('%s: scene %s, but map.json is %s' % (run, scene, m['name']))
    low, high, outline = m['ground']['z'], max(top(b) for b in m['boxes']), None
    x0, y0, x1, y1 = m['bounds']
    if scene == 'hercules_city':
        import yaml
        outline = np.array(yaml.safe_load(open(FENCE_CITY))['fence_area'], float)
        (x0, y0), (x1, y1) = outline.min(0), outline.max(0)
    return np.array([x0, y0, low]) - [MARGIN, MARGIN, BELOW], np.array([x1, y1, high]) + MARGIN, outline


def near(p, outline):
    """which points (x, y) lie inside the outline or at most MARGIN outside it"""
    odd, least = np.zeros(len(p), bool), np.full(len(p), np.inf)
    for a, b in zip(outline, np.roll(outline, -1, 0)):
        e, w = b - a, p - a
        u = np.clip((w @ e) / max(1e-12, e @ e), 0, 1)
        least = np.minimum(least, np.hypot(*(w - u[:, None] * e).T))
        if a[1] != b[1]:
            odd ^= ((a[1] > p[:, 1]) != (b[1] > p[:, 1])) & (p[:, 0] < a[0] + w[:, 1] / e[1] * e[0])
    return odd | (least <= MARGIN)


def simulator_ranges(run):
    """HERCULES: the LiDAR range of each robot as the simulator reported it to the bridge at the start"""
    path = os.path.join(run, 'launch.log')
    found = re.search(r'simulator vehicles: (\{.*\})', open(path, errors='replace').read()) if os.path.exists(path) else None
    if not found:
        raise ValueError('%s: the simulator\'s LiDAR ranges are not in launch.log; give them with --range-m' % run)
    vehicles = json.loads(found.group(1))
    return {r: float(vehicles[v]['lidar']['range_m']) for r, v in VEHICLE.items()}


def team(run, ranges=True):
    """(robots, their default range caps) of a run. A team larger than three is read from the run's
    scene_profile_env.txt: SKID_ROBOT_COUNT and, for the robots after robot3, SKID_R<n>_LIDAR. ranges=False: the caps are given
    by the caller, a HERCULES run is not asked for its own."""
    env, path = profile(run), os.path.join(run, 'scene_profile_env.txt')
    if env.get('SKID_SCENE', '').startswith('hercules_'):
        return list(ROBOTS), simulator_ranges(run) if ranges else {}
    robots, caps = list(ROBOTS), dict(RANGE)
    for n in range(4, int(env.get('SKID_ROBOT_COUNT', 3)) + 1):
        lidar = env.get('SKID_R%d_LIDAR' % n)
        if lidar not in LIDAR_RANGE:
            raise ValueError('%s: SKID_R%d_LIDAR=%s, no range known for it' % (path, n, lidar))
        robots.append('robot%d' % n); caps['robot%d' % n] = LIDAR_RANGE[lidar]
    return robots, caps


def covers(rng):
    """the caller's caps leave no robot to its sensor's own range"""
    return rng is not None and (not isinstance(rng, dict) or all(r in rng for r in ROBOTS))


def cap_for(robot, rng, caps=RANGE):
    if rng is None: return caps[robot]
    if isinstance(rng, dict): return rng[robot] if robot in rng else caps[robot]
    return float(rng)


def kf_records(path):
    b = open(path, 'rb').read(); o = 0
    while o + 4 <= len(b):
        if b[o:o + 4] != b'KFD1': raise ValueError('bad magic at %d' % o)
        try:
            kid, stamp, epoch = struct.unpack_from('<QdQ', b, o + 4); o += 28
            T = np.frombuffer(b, '<f8', 16, o).reshape(4, 4); o += 128
            o += 128  # T_ground
            K, = struct.unpack_from('<I', b, o); o += 4 + 8 * K + 24 * K
            N, = struct.unpack_from('<I', b, o); o += 4
            P = np.frombuffer(b, '<f4', 3 * N, o).reshape(N, 3); o += 12 * N
        except (struct.error, ValueError):
            return
        yield dict(id=kid, stamp=stamp, epoch=epoch, T=T, P=P)


def rot(r, p, y):  # as metrics.py
    r, p, y = map(math.radians, (r, p, y))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def gt_tracks(run):
    tr = {}
    for l in open(os.path.join(run, 'gt_lio_diag.jsonl')):
        try: r = json.loads(l)
        except ValueError: continue
        for rb, g in r['gt'].items():
            if g: tr.setdefault(rb, []).append((r['t'], g))
    return {rb: (np.array([t for t, _ in v]), np.array([g[:3] for _, g in v]), np.array([g[3:6] for _, g in v]))
            for rb, v in tr.items()}


def gt_at(track, t):  # as metrics.py: position linear, angles from the nearer sample
    ts = track[0]; i = int(np.searchsorted(ts, t))
    if i <= 0 or i >= len(ts): j = min(max(i, 0), len(ts) - 1); return track[1][j], rot(*track[2][j])
    a = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return track[1][i - 1] * (1 - a) + track[1][i] * a, rot(*track[2][i if a > .5 else i - 1])


def kabsch(A, B):
    ca, cb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T
    return R, cb - R @ ca


def fit(ks, track, mode):
    A = np.array([k['T'][:3, 3] for k in ks])
    G = [gt_at(track, k['stamp']) for k in ks]
    P = np.array([g[0] for g in G]); Rb = np.array([g[1] for g in G])
    o = np.zeros(3)
    for _ in range(20 if mode == 'sensor' else 1):
        B = P + Rb @ o
        R, t = kabsch(A, B)
        if mode != 'sensor': break
        # o minimising |R a + t - p - Rb o|: least squares over all keyframes
        r = (A @ R.T + t - P)
        o = np.linalg.lstsq(Rb.reshape(-1, 3), r.reshape(-1), rcond=None)[0]
    res = np.linalg.norm(A @ R.T + t - (P + Rb @ o), axis=1)
    return R, t, o, dict(rms_m=round(float(np.sqrt((res ** 2).mean())), 3), max_m=round(float(res.max()), 3),
                         lever_arm_body_m=[round(float(v), 3) for v in o])


def pack(c):
    c = c + (1 << 20)
    return (c[:, 0] << 42) | (c[:, 1] << 21) | c[:, 2]


def in_space(keys, where):
    lo, hi, outline = where
    m = (1 << 21) - 1
    c = (np.stack([(keys >> 42) & m, (keys >> 21) & m, keys & m], 1) - (1 << 20) + 0.5) * VOX
    ok = np.all((c >= lo) & (c <= hi), 1)
    if outline is not None and ok.any():
        cells, back = np.unique(c[ok][:, :2], axis=0, return_inverse=True)
        ok[ok] = near(cells, outline)[back.reshape(-1)]
    return keys[ok]


def cast(origin, W, rng):
    d = W - origin; r = np.linalg.norm(d, axis=1); ok = r > 1e-6
    d, r, W = d[ok], r[ok], W[ok]
    hit = r <= rng
    surf = np.unique(pack(np.floor(W[hit] / VOX).astype(np.int64)))
    u = d / r[:, None]
    free_len = np.where(hit, r - VOX, rng)
    free = [surf]
    smax = int(np.ceil(free_len.max() / STEP)) if len(free_len) else 0
    for s0 in range(0, smax, 64):          # in blocks of 64 samples: bounded memory
        s = (np.arange(s0, min(s0 + 64, smax)) * STEP)
        m = s[None, :] <= free_len[:, None]
        if not m.any(): break
        idx = np.nonzero(m)
        q = origin + u[idx[0]] * s[idx[1]][:, None]
        free.append(np.unique(pack(np.floor(q / VOX).astype(np.int64))))
    return surf, np.unique(np.concatenate(free))


def evaluate(run, times, mode='sensor', rng=None, scene=None):
    """rng: one range cap (m) for every robot, a dict robot -> cap, or None = each sensor's own max range (RANGE).
    scene: its name, None = the run's own."""
    where = space(run, scene)
    tracks = gt_tracks(run); out = {}; fits = {}; robots, caps = team(run, not covers(rng))
    for rb in robots:
        path = os.path.join(run, 'keyframes', rb + '.kfdump')
        if rb not in tracks or not os.path.exists(path): continue
        ks = sorted(kf_records(path), key=lambda k: k['stamp'])
        R, t, o, fits[rb] = fit(ks, tracks[rb], mode)
        surf, known, snap, pend_s, pend_k = np.zeros(0, np.int64), np.zeros(0, np.int64), {}, [], []
        todo = sorted(times)
        for k in ks + [None]:
            if k is None or (todo and k['stamp'] > todo[0]):
                surf = np.union1d(surf, np.concatenate(pend_s)) if pend_s else surf
                known = np.union1d(known, np.concatenate(pend_k)) if pend_k else known
                pend_s, pend_k = [], []
                while todo and (k is None or k['stamp'] > todo[0]):
                    snap[todo.pop(0)] = (surf.copy(), known.copy())
                if k is None or not todo: break
            Tw = R @ k['T'][:3, :3]; tw = R @ k['T'][:3, 3] + t
            W = k['P'].astype(np.float64) @ Tw.T + tw
            s, kn = cast(tw, W, cap_for(rb, rng, caps))
            pend_s.append(s); pend_k.append(kn)
            if len(pend_k) >= 20:
                surf = np.union1d(surf, np.concatenate(pend_s)); known = np.union1d(known, np.concatenate(pend_k))
                pend_s, pend_k = [], []
        out[rb] = {T: (in_space(a, where), in_space(b, where)) for T, (a, b) in snap.items()}
    return out, fits


# ---------------------------------------------------------------- C (metrics.py of --metrics-dir), re-implemented
def explored_c(run, times):
    """metrics.py explored(): body fit, 0.5 m keys of the returns, no range cap, no box; counts at times."""
    tracks = gt_tracks(run); res = {}; union = {T: [] for T in times}; fits = {}
    for rb in team(run, False)[0]:
        path = os.path.join(run, 'keyframes', rb + '.kfdump')
        if rb not in tracks or not os.path.exists(path): continue
        ks = list(kf_records(path))
        if len(ks) < 3: continue
        R, t, _, fits[rb] = fit(ks, tracks[rb], 'body')
        per = {T: [] for T in times}
        for k in ks:
            W = k['P'].astype(np.float64) @ (R @ k['T'][:3, :3]).T + (R @ k['T'][:3, 3] + t)
            kk = np.unique(pack(np.floor(W / VOX).astype(np.int64)))
            for T in times:
                if k['stamp'] <= T: per[T].append(kk)
        for T in times:
            u = np.unique(np.concatenate(per[T])) if per[T] else np.zeros(0, np.int64)
            res.setdefault(rb, {})[T] = len(u); union[T].append(u)
    for T in times:
        res.setdefault('team', {})[T] = len(np.unique(np.concatenate(union[T]))) if union[T] else 0
    return res, fits


def team_counts(res, T):
    return [len(np.unique(np.concatenate([res[r][T][i] for r in res]))) if res else 0 for i in (0, 1)]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run')
    ap.add_argument('--times', type=float, nargs='+', default=[300.0, 600.0, 900.0],
                    help='sim times (s); volume cumulative from sim 0 up to each')
    ap.add_argument('--fit', default='sensor', choices=('sensor', 'body'))
    ap.add_argument('--range-m', nargs='*', default=None,
                    help='cap for all robots (one number) or robotN=M entries; default: each sensor max range')
    ap.add_argument('--scene', help='campus, indoor, tunnel, mine, hercules_town or hercules_city; default: the run\'s own')
    ap.add_argument('--out', help='append rows to this CSV'); ap.add_argument('--label', default='')
    ap.add_argument('--reproduce-c', action='store_true', help='compare with metrics.py of the baseline framework on RUN')
    ap.add_argument('--metrics-dir', help='with --reproduce-c: the folder that holds metrics.py and kfdump.py '
                                          'of the baseline framework')
    a = ap.parse_args()
    if a.reproduce_c:
        if not a.metrics_dir:
            ap.error('--reproduce-c needs --metrics-dir')
        sys.dont_write_bytecode = True
        sys.path.insert(0, a.metrics_dir)
        argv, sys.argv = sys.argv, [sys.argv[0]]
        import metrics as M   # the original, read only
        sys.argv = argv
        ex = M.explored(a.run, M.jl(a.run + '/gt_lio_diag.jsonl'))
        grid = ex['t']; times = [grid[-1], grid[len(grid) // 2]]
        mine, fits = explored_c(a.run, times)
        for T in times:
            i = grid.index(T)
            for k in team(a.run, False)[0] + ['team']:
                if k in ex:
                    print(json.dumps({'t': T, 'who': k, 'metrics_py': ex[k][i], 'here': mine.get(k, {}).get(T)}))
        print(json.dumps({'fit_metrics_py': ex['lio_to_gt_fit'], 'fit_here': fits}))
        return
    rng = None
    if a.range_m:
        if len(a.range_m) == 1 and '=' not in a.range_m[0]: rng = float(a.range_m[0])
        else: rng = {k: float(v) for k, v in (e.split('=') for e in a.range_m)}
    times = sorted(a.times)
    res, fits = evaluate(a.run, times, a.fit, rng, a.scene)
    robots, caps = team(a.run, not covers(rng)); rows, lost = [], [r for r in robots if r not in res]
    if not res:
        sys.exit('%s: no robot has keyframes and ground truth, nothing to count' % a.run)
    if lost:
        print('NOT COUNTED, no keyframes or no ground truth: ' + ', '.join(lost), file=sys.stderr)
    for who in list(res) + ['team']:
        for T in times:
            n = team_counts(res, T) if who == 'team' else [len(res[who][T][0]), len(res[who][T][1])]
            row = dict(run=a.label or os.path.basename(a.run), who=who, t_s=T, E_surf_m3=n[0] * VOX ** 3,
                       E_known_m3=n[1] * VOX ** 3, fit=a.fit,
                       range_m=('team' if who == 'team' else cap_for(who, rng, caps)),
                       fit_residual=json.dumps(fits.get(who, {})))
            rows.append(row); print(json.dumps(row))
    if a.out:
        new = not os.path.exists(a.out)
        with open(a.out, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            if new: w.writeheader()
            w.writerows(rows)


if __name__ == '__main__':
    main()
