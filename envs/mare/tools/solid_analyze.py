#!/usr/bin/env python3
"""Analyzes solid_record.py output: python3 solid_analyze.py REC.npz
1. Each verified loop: SOLiD's relative pose (query keyframe in match keyframe) against ground truth's.
2. The loop-closing correction over time (solid pose vs fastlio pose at the same stamp): when it jumps.
3. Position error of fastlio and solid against ground truth (each placed at the first common pose)."""
import sys
import numpy as np


def T(r):
    x, y, z, qx, qy, qz, qw = r
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                 [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                 [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]]
    M[:3, 3] = [x, y, z]
    return M


def near(A, t, tol=0.06):
    k = np.searchsorted(A[:, 0], t)
    best = min((i for i in (k - 1, k) if 0 <= i < len(A)), key=lambda i: abs(A[i, 0] - t))
    return T(A[best, 1:8]) if abs(A[best, 0] - t) <= tol else None


yaw = lambda M: np.degrees(np.arctan2(M[1, 0], M[0, 0]))
wrap = lambda a: (a + 180) % 360 - 180
R = np.load(sys.argv[1])
gt, fl, so, lp = R['gt'], R['fastlio'], R['solid'], R['loops']
gt = gt[np.argsort(gt[:, 0])]; fl = fl[np.argsort(fl[:, 0])]; so = so[np.argsort(so[:, 0])]
t_start = fl[0, 0]
print('records: gt %d fastlio %d solid %d loops %d' % (len(gt), len(fl), len(so), len(lp)))

print('\n1. verified loops: SOLiD relative pose vs ground truth (query keyframe in match keyframe)')
print('   t_query  q->m   gt_dist  |dt| err  yaw err  score')
bad = 0
for L in lp:
    tq, tm, qi, mi, score, _, ver = L[:7]
    if not ver:
        continue
    Gq, Gm = near(gt, tq), near(gt, tm)
    if Gq is None or Gm is None:
        print('   %6.1f %3d->%-3d no ground truth at the stamps' % (tq - t_start, qi, mi)); continue
    G = np.linalg.inv(Gm) @ Gq
    S = T(L[8:15])
    dt = np.linalg.norm(S[:3, 3] - G[:3, 3]); dy = wrap(yaw(S) - yaw(G))
    bad += dt > 0.5 or abs(dy) > 5
    print('   %6.1f %3d->%-3d %6.2f m  %6.2f m %7.2f  %.3f%s' % (tq - t_start, qi, mi, np.linalg.norm(G[:3, 3]), dt, dy, score,
                                                           '  <-- wrong' if dt > 0.5 or abs(dy) > 5 else ''))
print('   wrong (>0.5 m or >5 deg): %d of %d verified' % (bad, int(lp[:, 6].sum()) if len(lp) else 0))

print('\n2. loop-closing correction (solid pose x fastlio pose^-1): jumps > 0.2 m between consecutive messages')
C = []
for r in so:
    F = near(fl, r[0], 0.02)
    if F is not None:
        Cm = T(r[1:8]) @ np.linalg.inv(F); C.append((r[0], *Cm[:3, 3], yaw(Cm)))
C = np.array(C)
jumps = 0
for i in range(1, len(C)):
    d = np.linalg.norm(C[i, 1:4] - C[i - 1, 1:4])
    if d > 0.2:
        jumps += 1
        lt = [l[0] - t_start for l in lp if l[6] and abs(l[7] - C[i, 0]) < 5]
        print('   t %6.1f  jump %.2f m (yaw %+.1f deg)  verified loops published within 5 s: %s' % (
            C[i, 0] - t_start, d, wrap(C[i, 4] - C[i - 1, 4]), np.round(lt, 1).tolist()))
print('   %d jumps; final correction %.2f m, yaw %.1f deg' % (jumps, np.linalg.norm(C[-1, 1:4]), C[-1, 4]))

print('\n3. position error against ground truth (aligned at the first common pose)')
for name, A in (('fastlio', fl), ('solid', so)):
    E, A0 = [], None
    for r in A:
        G = near(gt, r[0])
        if G is None:
            continue
        M = T(r[1:8])
        if A0 is None:
            A0 = G @ np.linalg.inv(M)
        E.append((r[0] - t_start, np.linalg.norm((A0 @ M)[:3, 3] - G[:3, 3])))
    E = np.array(E)
    worst = E[np.argsort(E[:, 1])[-3:]]
    print('   %-8s RMSE %.3f m  max %.3f m at t %s' % (name, np.sqrt(np.mean(E[:, 1] ** 2)), E[:, 1].max(),
                                                   np.round(worst[:, 0], 1).tolist()))
