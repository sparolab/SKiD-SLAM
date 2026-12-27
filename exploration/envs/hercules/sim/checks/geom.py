"""Exact ray casting against the map JSON (boxes, cylinders, ground plane) in numpy; the reference for the simulator's rays."""
import math, numpy as np
def rot(yaw, pitch, roll):
    y, p, r = map(math.radians, (yaw, pitch, roll)); c, s = math.cos, math.sin
    Z = np.array([[c(y), -s(y), 0], [s(y), c(y), 0], [0, 0, 1]]); Y = np.array([[c(p), 0, s(p)], [0, 1, 0], [-s(p), 0, c(p)]]); X = np.array([[1, 0, 0], [0, c(r), -s(r)], [0, s(r), c(r)]])
    return Z @ Y @ X
def qrot(q):   # (n, 4) wxyz -> (n, 3, 3)
    w, x, y, z = np.moveaxis(np.asarray(q, float), -1, 0)
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1).reshape(np.shape(w) + (3, 3))
class Map:
    def __init__(s, m):
        s.o = m.get('boxes', []); s.gz = m.get('ground', {}).get('z', 0.0)
        s.c = np.array([b['center'] for b in s.o], float).reshape(-1, 3); s.h = np.array([b['size'] for b in s.o], float).reshape(-1, 3) / 2
        s.R = np.array([rot(b.get('yaw_deg', 0), b.get('pitch_deg', 0), b.get('roll_deg', 0)) for b in s.o]).reshape(-1, 3, 3)
        s.cyl = np.array([b.get('shape', 'box') == 'cylinder' for b in s.o], bool)
    def cast(s, O, D, rng=60.0):
        """O (3,) or (n,3), D (n,3) unit. Returns range (inf = miss), object index (-2 ground, -1 none), distance of the hit point to the nearest object edge."""
        n = len(D); O = np.broadcast_to(np.asarray(O, float), (n, 3)); best = np.full(n, np.inf); idx = np.full(n, -1); edge = np.full(n, np.inf)
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (s.gz - O[:, 2]) / D[:, 2]; k = (t > 0) & np.isfinite(t); best[k] = t[k]; idx[k] = -2
            for i in range(len(s.o)):
                rad = np.linalg.norm(s.h[i]); dc = s.c[i] - O; along = np.einsum('ij,ij->i', dc, D); near = (np.einsum('ij,ij->i', dc, dc) - along**2 <= rad**2 + 1e-9) & (along > -rad)
                k = np.nonzero(near)[0]
                if not len(k): continue
                o = (O[k] - s.c[i]) @ s.R[i]; d = D[k] @ s.R[i]; h = s.h[i]
                if s.cyl[i]:
                    r = h[0]; a = d[:, 0]**2 + d[:, 1]**2; b = o[:, 0] * d[:, 0] + o[:, 1] * d[:, 1]; c = o[:, 0]**2 + o[:, 1]**2 - r * r; q = b * b - a * c
                    sq = np.sqrt(np.where(q >= 0, q, np.nan)); ax = a < 1e-18; t1, t2 = (-b - sq) / a, (-b + sq) / a; t1[ax] = np.where(c[ax] <= 0, -np.inf, np.nan); t2[ax] = np.where(c[ax] <= 0, np.inf, np.nan); q = np.where(ax, np.where(c <= 0, 1.0, -1.0), q); z1, z2 = (-h[2] - o[:, 2]) / d[:, 2], (h[2] - o[:, 2]) / d[:, 2]
                    lo = np.fmax(t1, np.minimum(z1, z2)); hi = np.fmin(t2, np.maximum(z1, z2)); ok = (q >= 0) & (lo <= hi) & (lo > 0)
                else:
                    t1, t2 = (-h - o) / d, (h - o) / d; lo = np.nanmax(np.minimum(t1, t2), 1); hi = np.nanmin(np.maximum(t1, t2), 1); ok = (lo <= hi) & (lo > 0)
                ok &= lo < best[k]; j = k[ok]; best[j] = lo[ok]; idx[j] = i; p = np.abs(o[ok] + d[ok] * lo[ok, None])
                if s.cyl[i]: rr = np.hypot(p[:, 0], p[:, 1]); edge[j] = np.maximum(np.abs(h[2] - p[:, 2]), np.abs(h[0] - rr))
                else: g = np.sort(np.abs(h - p), 1); edge[j] = g[:, 1]
        edge[idx == -2] = np.inf; m = best > rng; best[m] = np.inf; idx[m] = -1; return best, idx, edge
def beams(l):   # sensor directions (forward-left-up), [column, channel]
    az = 2 * np.pi * np.arange(l['columns']) / l['columns'] - np.pi; el = np.radians(l['elev_min_deg'] + (l['elev_max_deg'] - l['elev_min_deg']) * np.arange(l['channels']) / max(1, l['channels'] - 1))
    A, E = np.meshgrid(az, el, indexing='ij'); return np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1)
