#!/usr/bin/env python3
"""check_map.py [out.json] [--rays 200]: rerun on every new map, against the running simulator (it reads the map from the simulator's hub.json).
For every spawned object compares JSON geometry with (1) the render mesh, (2) the collision shape and (3) rays: simple and complex (= LiDAR) traces from
points 0.3-15 m outside every object, aimed at its surface; and (4) the same rays in both MuJoCo worlds (mj_ray). Exit code 1 if a limit fails."""
import argparse, json, sys, numpy as np, mujoco
from geom import Map
from hercules_client import Hercules
import mj_world
ap = argparse.ArgumentParser(); ap.add_argument('out', nargs='?'); ap.add_argument('--rays', type=int, default=200); ap.add_argument('--hub', help='hub.json of the run (default: newest under /out)'); a = ap.parse_args()
import glob, os
h = Hercules(); info = h.info(); hubp = a.hub or max(glob.glob('/out/*/hub.json'), key=os.path.getmtime); mp = json.load(open(hubp))['map']; M = Map(mp)
objs = h.map_objects(); assert [o['name'] for o in objs] == [b.get('name') for b in mp['boxes']], 'objects differ from the map'
R = dict(map=info['map'], n=len(objs)); worst = dict(render=0.0, simple=0.0, coverage=0.0); facets = {}
def surf(P, half, cyl):   # how far vertices are from the corner set (box) / the exact lateral + cap edges (cylinder)
    if cyl: return np.abs(np.maximum(np.hypot(P[:, 0], P[:, 1]) - half[0], np.abs(P[:, 2]) - half[2]))
    return np.abs((np.abs(P) - half).max(1))                   # signed distance to the box surface (face vertices are fine)
for o, b in zip(objs, mp['boxes']):
    half = np.array(b['size']) / 2; cyl = b.get('shape') == 'cylinder'; assert o['collision_enabled'] and o['simple_other_elements'] == 0, o['name']
    for key, k in (('render_vertices', 'render'), ('simple_collision_vertices', 'simple')):
        P = np.array(o[key]); assert len(P) >= 8, (o['name'], key, len(P))
        if cyl: P_ = P[np.hypot(P[:, 0], P[:, 1]) > 1e-3 * half[0] + 1e-6]; ang = np.unique(np.round(np.degrees(np.arctan2(P_[:, 1], P_[:, 0])) % 360, 2)); facets[k] = len(ang); worst.setdefault('cyl_' + k, 0.0); worst['cyl_' + k] = max(worst['cyl_' + k], float(surf(P_, half, True).max()))
        else: worst[k] = max(worst[k], float(surf(P, half, False).max())); worst['coverage'] = max(worst['coverage'], float(np.abs(np.abs(P).max(0) - half).max()), float(np.abs(P.max(0) + P.min(0)).max()))
R['vertex_error_m'] = worst; R['cylinder_facets'] = facets
rng = np.random.default_rng(0); O, D, T = [], [], []
for i in range(len(objs)):
    hs, n = M.h[i], a.rays; f = rng.integers(0, 3, n); s = rng.choice([-1, 1], n); q = rng.uniform(-1, 1, (n, 3)) * hs
    if M.cyl[i]:
        th = rng.uniform(0, 2 * np.pi, n); side = f < 2; rad = np.where(side, hs[0], hs[0] * np.sqrt(rng.uniform(0, 1, n))); q = np.stack([rad * np.cos(th), rad * np.sin(th), np.where(side, q[:, 2], s * hs[2])], 1); N = np.where(side[:, None], np.stack([np.cos(th), np.sin(th), 0 * th], 1), np.stack([0 * th, 0 * th, s], 1))
    else: q[np.arange(n), f] = s * hs[f]; N = np.zeros((n, 3)); N[np.arange(n), f] = s
    u = N + rng.normal(0, .6, (n, 3)); u /= np.linalg.norm(u, axis=1)[:, None]; u[np.einsum('ij,ij->i', u, N) < .05] = N[np.einsum('ij,ij->i', u, N) < .05]
    p = M.c[i] + q @ M.R[i].T; w = u @ M.R[i].T; o = p + w * rng.uniform(.3, 15, n)[:, None]; k = o[:, 2] > M.gz + .02; O.append(o[k]); D.append(-w[k])
O, D = np.concatenate(O), np.concatenate(D)
ex = np.empty(len(O)); idx = np.empty(len(O), int); edge = np.empty(len(O))
for b in range(0, len(O), 20000): ex[b:b + 20000], idx[b:b + 20000], edge[b:b + 20000] = M.cast(O[b:b + 20000], D[b:b + 20000], 60.0)
# origins inside another object are not valid test rays
ins = np.zeros(len(O), bool)
for i in range(len(objs)): q = np.abs((O - M.c[i]) @ M.R[i]); ins |= (np.hypot(q[:, 0], q[:, 1]) < M.h[i][0] + .01) & (q[:, 2] < M.h[i][2] + .01) if M.cyl[i] else (q < M.h[i] + .01).all(1)
good = ~ins & (edge > .01) & (idx >= 0); fail = []
def score(name, r, limit, dis_limit=1e-4):
    e = np.abs(np.where(r < 0, np.inf, r) - ex)[good]; cy = M.cyl[idx[good]]; res = {}
    for s, k in (('box', ~cy), ('cylinder', cy)):
        if not k.any(): continue
        x = e[k]; big = x > .05; res[s] = dict(rays=int(k.sum()), p50_mm=1000 * float(np.median(x[~big])), p999_mm=1000 * float(np.percentile(x[~big], 99.9)), max_mm=1000 * float(x[~big].max()), disagree_pct=100 * float(big.mean()))
        if limit and (res[s]['p999_mm'] > limit * 1000 or big.mean() > dis_limit): fail.append('%s/%s' % (name, s))
    R[name] = res; print(name, json.dumps(res))
score('unreal_complex_lidar', h.trace(O, D, 60.0, True)[0], .01); score('unreal_simple', h.trace(O, D, 60.0, False)[0], .01)      # both go through the simulator's castRay()
for rob in ('go2', 'husky'):
    m, d = mj_world.build(rob, mp); d.qpos[0:3] = (0, 0, 500); mujoco.mj_forward(m, d); g = np.zeros(1, np.int32)
    score('mujoco_' + rob, np.array([mujoco.mj_ray(m, d, o, v, None, 1, -1, g) for o, v in zip(O, D)]), .001)
if max(worst['render'], worst['simple'], worst['coverage']) > .001: fail.append('box shape')
R['rays_used'] = int(good.sum()); R['fail'] = fail; print('vertices', worst, 'facets', facets); print('rays used %d of %d; %s' % (good.sum(), len(good), 'PASS' if not fail else 'FAIL ' + str(fail)))
print('cylinders: the Unreal mesh is a prism that encloses the true cylinder (vertex error above = its corners); LiDAR rays are cut with the exact cylinder') if M.cyl.any() else None
if a.out: json.dump(R, open(a.out, 'w'), indent=1)
sys.exit(1 if fail else 0)
