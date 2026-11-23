"""Ground-tangent representation of a LiDAR scan for GSAT (levelled body frame, metres).

A smooth ground surface z = s(x, y) (plane + low-frequency sines/cosines over the 24 m window) is fitted to the
10th-percentile height of every 1 m cell, iteratively down-weighting samples above it (rocks). Each point keeps
x, y; z becomes its offset along the surface normal, and the 4th channel holds the surface slope there
(degrees / 30, Perseverance's rated limit). Rocks then stand perpendicular to the ground at offset > 0, while
the terrain's own slope is carried explicitly instead of hiding in z."""
import numpy as np

L = 24.0


def basis(a, b):
    cols = [np.ones_like(a), a, b]
    for k in (1, 2):
        for t in (a, b, a + b, a - b):
            cols += [np.sin(2 * np.pi * k * t / L), np.cos(2 * np.pi * k * t / L)]
    return np.stack(cols, 1)


def fit_surface(p):
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    key = (np.floor(x).astype(int) + 50) * 1000 + (np.floor(y).astype(int) + 50)
    o = np.lexsort((z, key)); ks, zs = key[o], z[o]
    u, st, cnt = np.unique(ks, return_index=True, return_counts=True)
    m = cnt >= 3
    gz = zs[st + (cnt * 0.1).astype(int)][m]; gx = (u // 1000 - 50 + 0.5)[m]; gy = (u % 1000 - 50 + 0.5)[m]
    if len(gz) < 20:
        return None
    A = basis(gx, gy); w = np.ones(len(gz))
    for _ in range(4):
        c = np.linalg.lstsq(A * w[:, None], gz * w, rcond=None)[0]
        w = np.where(gz - A @ c > 0.15, 0.05, 1.0)
    return c


def surface_slope(c, x, y, e=1e-3):
    """Slope (degrees) of the fitted surface c at (x, y)."""
    s = basis(x, y) @ c
    gx = (basis(x + e, y) @ c - s) / e; gy = (basis(x, y + e) @ c - s) / e
    return np.degrees(np.arctan(np.hypot(gx, gy)))


def to_tangent(p, c=None):
    """p: (N, >=3) float -> (N, 4) float32 [x, y, normal offset, slope/30deg]; c: fitted surface (or fit here)."""
    p = np.asarray(p, np.float64)
    if c is None:
        c = fit_surface(p)
    out = np.zeros((len(p), 4), np.float32); out[:, :2] = p[:, :2]
    if c is None:
        out[:, 2] = p[:, 2]; return out
    s = basis(p[:, 0], p[:, 1]) @ c; e = 1e-3
    gx = (basis(p[:, 0] + e, p[:, 1]) @ c - s) / e; gy = (basis(p[:, 0], p[:, 1] + e) @ c - s) / e
    n = np.sqrt(1 + gx ** 2 + gy ** 2)
    off = (p[:, 2] - s) / n
    off[off == 0] = 1e-4          # GSAT treats z == 0 as pillar padding
    out[:, 2] = off; out[:, 3] = np.degrees(np.arctan(np.hypot(gx, gy))) / 30.0
    return out
