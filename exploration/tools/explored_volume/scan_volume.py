#!/usr/bin/env python3
"""scan_volume.py: explored volume "E" of a run from the recorded scans only (python3 + numpy; no planner map).

  scan_volume.py RUN_DIR [--times 300 600 900] [--range-m [R | robotN=M ...]] [--fit sensor|body] [--out CSV]
  scan_volume.py --reproduce-c RUN_DIR      C (the baseline framework's metrics.py) re-implemented here vs the original module

Inputs, recorded by our runs and the baseline runs alike:
  <run>/keyframes/<robot>.kfdump   official_keyframe_adapter.cpp, record "KFD1": stamp, the keyframe's LIO sensor
                                   pose T in the robot's own map, the scan points (0.5 m voxelised) in the sensor
                                   frame; about 1 keyframe per s on both sides
  <run>/gt_lio_diag.jsonl          "gt": robot -> [x, y, z, roll, pitch, yaw (deg)], 2 Hz (robot3 from t = 8 s)

Placement: one rigid world <- map fit per robot (Kabsch, no scale) of the keyframe sensor positions to GT:
  --fit sensor (E)  GT sensor positions = GT body position + R_body o; the lever arm o (body frame) is solved with
                    the fit by least squares (alternating, 20 iterations). It comes out as the URDF mount (ANYmal
                    0.25 m ahead); o and the residuals are reported.
  --fit body        GT body positions (as the baseline framework's metrics.py, "C").
Each keyframe is cast from its placed sensor origin into one world grid of 0.5 m voxels (the scans are stored
voxelised at 0.5 m: nothing finer is recorded), keys floor(p / 0.5). A voxel counts if its centre lies in the campus
box (campus.dae AABB in world, campus_volume.py of the baseline framework: x [-219.13, 131.91], y [-181.31, 162.90],
z [-19.86, 45.13]).
  E_surf   voxels holding a return within the range cap of the sensor
  E_known  E_surf plus the voxels a ray passes: samples every 0.25 m (half a voxel) from the origin to 0.5 m short
           of the return; a return beyond the cap is a free ray up to the cap and no surface
  m^3 = count x 0.125, per robot and as the team union, cumulative from sim 0 to each time (keyframes stamp <= t).
Range cap: by default each sensor's own simulated max range (RANGE below, from the URDF); --range-m for the
sensitivity (30 / 60 / 130 m).
Not recorded, hence not counted on either side: rays without a return (sky, beyond max range) and the scans between
keyframes."""
import argparse, csv, json, math, os, struct, sys
import numpy as np

VOX, STEP = 0.5, 0.25
LO = np.array([-219.13, -181.31, -19.86]); HI = np.array([131.91, 162.90, 45.13])
ROBOTS = ('robot1', 'robot2', 'robot3')


# Each robot's LiDAR max range in the simulation (skid_hardware/urdf): robot1 Scout OS1-64, max_range 130 m
# (ouster_os1_64_sim.urdf.xacro:4); robot2 ANYmal C Livox Avia (anymal_c.launch lidar_type avia), max_range 200 m
# (livox_sim.urdf.xacro:9); robot3 drone 2 x Mid-360, max_range 200 m (drone.urdf.xacro:99, 108). Same platforms in
# the baseline runs; another platform or LiDAR needs its own entry (--range-m robotN=M).
RANGE = {'robot1': 130.0, 'robot2': 200.0, 'robot3': 200.0}
LIDAR_RANGE = {'os1': 130.0, 'avia': 200.0, 'mid360': 200.0}   # the same URDF values by LiDAR


def team(run):
    """(robots, their default range caps) of a run. A team larger than three is read from the run's
    scene_profile_env.txt: SKID_ROBOT_COUNT and, for the robots after robot3, SKID_R<n>_LIDAR."""
    env, path = {}, os.path.join(run, 'scene_profile_env.txt')
    if os.path.exists(path):
        env = dict(l.rstrip('\n').split('=', 1) for l in open(path) if '=' in l)
    robots, caps = list(ROBOTS), dict(RANGE)
    for n in range(4, int(env.get('SKID_ROBOT_COUNT', 3)) + 1):
        lidar = env.get('SKID_R%d_LIDAR' % n)
        if lidar not in LIDAR_RANGE:
            raise ValueError('%s: SKID_R%d_LIDAR=%s, no range known for it' % (path, n, lidar))
        robots.append('robot%d' % n); caps['robot%d' % n] = LIDAR_RANGE[lidar]
    return robots, caps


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


def in_box(keys):
    m = (1 << 21) - 1
    c = (np.stack([(keys >> 42) & m, (keys >> 21) & m, keys & m], 1) - (1 << 20) + 0.5) * VOX
    return keys[np.all((c >= LO) & (c <= HI), 1)]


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


def evaluate(run, times, mode='sensor', rng=None):
    """rng: one range cap (m) for every robot, a dict robot -> cap, or None = each sensor's own max range (RANGE)."""
    tracks = gt_tracks(run); out = {}; fits = {}; robots, caps = team(run)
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
        out[rb] = {T: (in_box(a), in_box(b)) for T, (a, b) in snap.items()}
    return out, fits


# ---------------------------------------------------------------- C (the baseline framework's metrics.py), re-implemented
def explored_c(run, times):
    """metrics.py explored(): body fit, 0.5 m keys of the returns, no range cap, no box; counts at times."""
    tracks = gt_tracks(run); res = {}; union = {T: [] for T in times}; fits = {}
    for rb in team(run)[0]:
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
            for k in team(a.run)[0] + ['team']:
                if k in ex:
                    print(json.dumps({'t': T, 'who': k, 'metrics_py': ex[k][i], 'here': mine.get(k, {}).get(T)}))
        print(json.dumps({'fit_metrics_py': ex['lio_to_gt_fit'], 'fit_here': fits}))
        return
    rng = None
    if a.range_m:
        if len(a.range_m) == 1 and '=' not in a.range_m[0]: rng = float(a.range_m[0])
        else: rng = {k: float(v) for k, v in (e.split('=') for e in a.range_m)}
    times = sorted(a.times)
    res, fits = evaluate(a.run, times, a.fit, rng)
    rows = []
    for who in list(res) + ['team']:
        for T in times:
            n = team_counts(res, T) if who == 'team' else [len(res[who][T][0]), len(res[who][T][1])]
            row = dict(run=a.label or os.path.basename(a.run), who=who, t_s=T, E_surf_m3=n[0] * VOX ** 3,
                       E_known_m3=n[1] * VOX ** 3, fit=a.fit,
                       range_m=('team' if who == 'team' else cap_for(who, rng, team(a.run)[1])),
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
