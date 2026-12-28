#!/usr/bin/env python3
"""analyze_full.py <outdir>: scores a run_full.py run against the limits in EXPECTED.md. Everything in z up (map frame, forward-left-up). Writes metrics.json."""
import json, sys, os, numpy as np
from geom import Map, qrot, beams
from hercules_client import ned_to_zup as Z, quat_ned_to_zup as Q
D = sys.argv[1]; info = json.load(open(D + '/info.json')); ev = {e[0]: e[1] for e in json.load(open(D + '/events.json'))['events']}; hub = json.load(open(D + '/hub.json')); M = Map(hub['map']); out = {}
def expm(w):
    a = np.linalg.norm(w, axis=1); k = np.where(a > 1e-12, np.sin(a / 2) / np.maximum(a, 1e-12), 0.5); return np.hstack([np.cos(a / 2)[:, None], w * k[:, None]])
def qm(a, b): w1, x1, y1, z1 = np.moveaxis(a, -1, 0); w2, x2, y2, z2 = np.moveaxis(b, -1, 0); return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], -1)
def logq(q): q = np.where(q[..., :1] < 0, -q, q); n = np.linalg.norm(q[..., 1:], axis=-1, keepdims=True); return q[..., 1:] * np.where(n > 1e-12, 2 * np.arctan2(n, q[..., :1]) / np.maximum(n, 1e-12), 2.0)
conj = lambda q: q * [1, -1, -1, -1]
for v in ('Husky1', 'Go2', 'Drone1'):
    z = np.load('%s/%s.npz' % (D, v)); r = {}; it = z['imu_t'].astype(np.int64); pt = z['pose_t'].astype(np.int64); g, a = Z(z['imu'][:, :3]), Z(z['imu'][:, 3:]); L = np.array(info['vehicles'][v]['imu_position_flu_m'])
    i0 = np.searchsorted(pt, it[0]); n = min(len(it), len(pt) - i0) if pt[0] <= it[0] else 0
    if pt[0] > it[0]: k = np.searchsorted(it, pt[0]); it, g, a = it[k:], g[k:], a[k:]; i0 = 0; n = min(len(it), len(pt))
    it, g, a = it[:n], g[:n], a[:n]; P = z['pose'][i0:i0 + n]; assert (pt[i0:i0 + n] == it).all()
    t = it * 1e-9; p, q, vel, w = Z(P[:, :3]), Q(P[:, 3:7]), Z(P[:, 7:10]), Z(P[:, 10:13]); R = qrot(q); dt = 0.005
    d = np.diff(z['imu_t'].astype(np.int64)); mv = (t > ev['straight']) & (t < ev['end'])
    r['I1'] = [bool((d > 0).all()), (d > 0).all()]; r['I2'] = [len(d) / (d.sum() * 1e-9), 196 <= len(d) / (d.sum() * 1e-9) <= 204]; r['I3'] = [int((d > 1e7).sum()), (d > 1e7).sum() == 0]
    moving = (np.linalg.norm(vel, axis=1) > 0.05) | (np.linalg.norm(w, axis=1) > 0.05); same = (np.diff(z['imu'][:n], axis=0) == 0).all(1) & moving[1:]; r['I4'] = [100 * same.sum() / max(1, moving[1:].sum()), same.sum() < 0.05 * moving[1:].sum()]
    dq = logq(qm(conj(q[:-1]), q[1:]))                    # exact body rotation per 5 ms
    for s, (b, e) in dict(left=('left', 'stop_left'), right=('right', 'stop_right')).items():
        k = np.nonzero((t[1:] > ev[b]) & (t[1:] <= ev[e]))[0]; gt = dq[k].sum(0); im = g[1:][k].sum(0) * dt; ax = np.abs(gt) >= np.pi / 2; sc = (im / gt)[ax]; r['I5_' + s] = [sc.tolist(), bool(ax.any() and ((sc > .98) & (sc < 1.02)).all())]
    er = []
    for b in range(0, n - 2001, 400):
        qi = np.array([1.0, 0, 0, 0]); 
        for x in expm(g[b + 1:b + 2001] * dt): qi = qm(qi, x)
        er.append(np.degrees(np.linalg.norm(logq(qm(conj(qm(conj(q[b]), q[b + 2000])), qi)))))
    r['I6'] = [float(np.percentile(er, 95)), np.percentile(er, 95) <= 0.5]
    k = (t > ev['static']) & (t < ev['static'] + 20); an, gn = np.linalg.norm(a[k], axis=1).mean(), np.linalg.norm(g[k], axis=1).mean(); r['I7'] = [[an, gn], abs(an - 9.81) <= .05 and gn <= .002]
    vs = vel + np.einsum('nij,nj->ni', R, np.cross(w, L)); Rm = R[:-1]; aw = np.einsum('nij,nj->ni', Rm, a[1:]) - [0, 0, 9.80665]; c = np.vstack([np.zeros(3), np.cumsum(aw * dt, 0)]); m = 400
    e = (c[m:] - c[:-m]) - (vs[m:] - vs[:-m]); e = e[(t[:-m] > ev['static'])]; r['I8'] = [float(np.sqrt((e**2).sum(1).mean())), np.sqrt((e**2).sum(1).mean()) <= 0.1]
    r['N1'] = [[int(len(np.unique(d)) == 1 and d[0] == 5000000), int(z['dropped'][0])], bool((d == 5000000).all() and z['dropped'][0] == 0)]
    dp = np.diff(z['pose_t'].astype(np.int64)); r['N2'] = [[1e9 / dp.mean(), dp.max() * 1e-6], bool(dp.max() <= 2e7 and z['dropped'][1] == 0)]
    r['MJ_or_state_gyro_vs_pose'] = [float(np.abs(g[1:] - dq / dt).max()), True]
    # ---- LiDAR
    l = info['vehicles'][v]['lidar']; B = beams(l); lp = Z(np.array(info['vehicles'][v]['lidar_position_frd_m'])); st = z['scan_t'].astype(np.int64); ds = np.diff(st) * 1e-9; off = np.concatenate([[0], np.cumsum(z['scan_n'])])
    f = (len(st) - 1) / ((st[-1] - st[0]) * 1e-9); r['L1'] = [f, 9.5 <= f <= 10.5]; r['L2'] = [[float(ds.max() * 1000), int(z['dropped'][2])], bool((ds > 0).all() and ds.max() <= .15 and (np.diff(z['scan_seq']) == 1).all())]
    others = [(np.load('%s/%s.npz' % (D, x))) for x in ('Drone1',) if x != v]; O_ = [(x['pose_t'].astype(np.int64), Z(x['pose'][:, :3])) for x in others]
    st_rms, mv_rms, errs, dis, tot, selfh, sect, full, robot = [], [], [], 0, 0, 0, True, True, 0
    for i in range(0, len(st), 10):
        s = slice(off[i], off[i + 1]); c, h = z['col'][s].astype(int), z['ch'][s].astype(int); rr = np.full((l['columns'], l['channels']), np.inf); rr[c, h] = np.linalg.norm(z['xyz'][s], axis=1)
        pp, qq = Z(z['scan_pose'][i, :3]), Q(z['scan_pose'][i, 3:7]); Ri = qrot(qq); o = pp + Ri @ lp; dirs = B.reshape(-1, 3) @ Ri.T; ex, idx, edge = M.cast(o, dirs, l['range_m']); m_ = rr.reshape(-1)
        direct = np.abs(Z(z['xyz'][s]) - B[c, h] * rr[c, h][:, None]).max() if len(c) else 0; full &= direct < 1e-3
        ok = np.ones(len(ex), bool)
        for ot, op in O_:                                 # beams that pass the drone's body
            dv = op[np.clip(np.searchsorted(ot, st[i]), 0, len(ot) - 1)] - o; al = dirs @ dv; ok &= ~((np.einsum('i,i->', dv, dv) - al**2 < 0.6**2) & (al > 0))
        near_rng = np.abs(ex - l['range_m']) < .01; k = ok & (edge > .01) & ~near_rng; hit, eh = np.isfinite(m_), np.isfinite(ex); dis += int((hit[k] != eh[k]).sum()); tot += int(k.sum())
        b = k & hit & eh; e = np.abs(m_[b] - ex[b]); big = e > 0.05; bx = idx[b] >= 0; dis += int(big.sum()); errs.append(e[bx & ~big].astype(np.float32)); selfh += int((ok & hit & (m_ < 1.0) & (m_ < ex - .01)).sum()); robot += int((~ok & hit & (m_ < ex - .01)).sum())
        rms = float(np.sqrt((e[~big]**2).mean())); (st_rms if st[i] * 1e-9 < ev['takeoff'] else mv_rms).append(rms)
        az = (np.arange(l['columns']) * 12 // l['columns']); H = hit.reshape(rr.shape).any(1); E_ = eh.reshape(rr.shape).any(1); sect &= all(H[az == q_].any() or not E_[az == q_].any() for q_ in range(12))
    errs = np.concatenate(errs); r['L3_static_cm'] = [100 * max(st_rms), max(st_rms) <= .03]; r['L3_moving_p95_cm'] = [100 * float(np.percentile(mv_rms, 95)), np.percentile(mv_rms, 95) <= .03]; r['L4'] = [[bool(full), bool(sect)], bool(full and sect)]
    r['N3'] = [selfh, selfh == 0]; r['N4'] = [dict(p999_mm=1000 * float(np.percentile(errs, 99.9)), max_mm=1000 * float(errs.max()), rays=int(len(errs)), disagree_pct=100 * dis / tot), bool(np.percentile(errs, 99.9) <= .01 and dis <= 1e-4 * tot)]; r['returns_on_drone'] = [robot, True]
    # C2: time shift of the pose that explains turning scans best
    sh = np.arange(-60, 61, 5); best = []; P0 = z['pose_t'].astype(np.int64); allp, allq, W = Z(z['pose'][:, :3]), Q(z['pose'][:, 3:7]), np.abs(z['pose'][:, 12])
    for i in range(len(st)):
        j = np.searchsorted(P0, st[i])
        if j < 20 or j + 20 >= len(P0) or W[j - 12:j + 13].min() < np.radians(10) or len(best) >= 60 or i % 3: continue
        s = slice(off[i], off[i + 1], 37); u = Z(z['xyz'][s]); rg = np.linalg.norm(u, axis=1); u = u / rg[:, None]; cst = []
        for x in sh: jj = j + x // 5; Rj = qrot(allq[jj]); ex, _, _ = M.cast(allp[jj] + Rj @ lp, u @ Rj.T, 61); e = np.abs(ex - rg); cst.append(np.minimum(np.where(np.isfinite(e), e, 1), 1).mean())
        best.append(sh[int(np.argmin(cst))])
    best = np.array(best); p90 = float(np.percentile(np.abs(best), 90)) if len(best) else None; r['C2_ms'] = [dict(median=float(np.median(best)), p90abs=p90, std=float(best.std()), scans=len(best)), bool(p90 <= 5 or best.std() <= 2)]
    # ---- motion
    yaw = np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0])); sp = np.linalg.norm(vel[:, :2], axis=1); cs = dict(Husky1=.5, Go2=.5, Drone1=1.)[v]; ca = dict(Husky1=1., Go2=.8, Drone1=3.)[v]
    k = (t > ev['straight'] + 1) & (t < ev['stop1']); ratio = sp[k].mean() / cs; tl = [float(np.degrees(yaw[np.searchsorted(t, ev['stop_' + s])] - yaw[np.searchsorted(t, ev[s])])) for s in ('left', 'right')]; k = (t > ev['accel']) & (t < ev['brake'] + 1); pk = sp[k].max(); fin = sp[(t > ev['end'] - 1) & (t < ev['end'])].max()
    r['M1'] = [dict(straight_ratio=ratio, turns_deg=tl, peak=pk, final=fin), bool(.5 <= ratio <= 1.5 and min(map(abs, tl)) >= 360 and pk >= .5 * ca and fin < .05)]; r['reader_cpu'] = [float(z['cpu']), True]
    out[v] = r
json.dump(out, open(D + '/metrics.json', 'w'), indent=1, default=lambda x: x.item() if hasattr(x, 'item') else str(x))
for k in out['Go2']: print('%-26s' % k, ' | '.join('%s %s' % ('PASS' if out[v][k][1] else 'FAIL', json.dumps(json.loads(json.dumps(out[v][k][0], default=lambda x: x.item())), default=str)[:95]) for v in out))
