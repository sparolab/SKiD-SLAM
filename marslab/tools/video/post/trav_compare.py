# Same terrain, two rules: CUTE continuous cost vs GBPlanner slope>30deg on a 0.5 m elevation grid.
import sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
sys.path.insert(0, '.'); import rviz3d as R
def accum(npz):
    d = np.load(npz); G = R.WorldGrid(lo=(-200.0, -200.0), size=(400.0, 400.0))
    for k in range(len(d['info'])): G.add(d['maps'][k].astype(float), d['elev'][k], d['info'][k])
    return G, d['gt']
Gc, gc = accum('ov_cute/single.npz'); Gg, gg = accum('ov_gbp/single02.npz')
def bbox(G):
    ok = np.isfinite(G.T); I, J = np.where(ok); return I.min(), I.max() + 1, J.min(), J.max() + 1
def slope_rule(E, res=0.2, k=5):
    n0, n1 = E.shape[0] // k * k, E.shape[1] // k * k
    e = np.nanmean(E[:n0, :n1].reshape(n0 // k, k, n1 // k, k), axis=(1, 3))
    gy, gx = np.gradient(e, res * k); s = np.arctan(np.hypot(gx, gy))
    a = np.where(np.isfinite(s), (s > np.radians(30)).astype(float), np.nan)
    return np.kron(a, np.ones((k, k)))
i0, i1, j0, j1 = bbox(Gc)
Tc = Gc.T[i0:i1, j0:j1]; Ec = Gc.E[i0:i1, j0:j1]; Sg = slope_rule(Ec); Tc = Tc[:Sg.shape[0], :Sg.shape[1]]
ext = [-200 + j0 * 0.2, -200 + (j0 + Sg.shape[1]) * 0.2, -200 + i0 * 0.2, -200 + (i0 + Sg.shape[0]) * 0.2]
ok = np.isfinite(Tc) & np.isfinite(Sg)
cute_h = (Tc > 0.3) & ok; gbp_h = (Sg > 0.5) & ok
print(f'CUTE-run area {ok.sum()*0.04:.0f} m2 | CUTE cost>0.3 (edge limit): {cute_h.sum()/ok.sum()*100:.2f}% | CUTE>0.4 (sample limit): {((Tc>0.4)&ok).sum()/ok.sum()*100:.2f}% | GBP slope>30deg: {gbp_h.sum()/ok.sum()*100:.2f}%')
print(f'  CUTE-only hazard {(cute_h&~gbp_h).sum()*0.04:.0f} m2, GBP-only {(gbp_h&~cute_h).sum()*0.04:.0f} m2, both {(cute_h&gbp_h).sum()*0.04:.0f} m2')
i0, i1, j0, j1 = bbox(Gg); Tg = Gg.T[i0:i1, j0:j1]; okg = np.isfinite(Tg)
extg = [-200 + j0 * 0.2, -200 + j1 * 0.2, -200 + i0 * 0.2, -200 + i1 * 0.2]
print(f'GBP-run own map area {okg.sum()*0.04:.0f} m2 | slope>30deg {np.nansum(Tg)/okg.sum()*100:.2f}%')
from matplotlib.colors import ListedColormap
fig, ax = plt.subplots(2, 2, figsize=(16, 11))
im = ax[0, 0].imshow(Tc, origin='lower', extent=ext, cmap='RdYlGn_r', vmin=0, vmax=0.8); plt.colorbar(im, ax=ax[0, 0], fraction=0.03)
ax[0, 0].set_title('(a) CUTE run: CUTE continuous cost (0.2 m)')
ax[0, 1].imshow(Sg, origin='lower', extent=ext, cmap=ListedColormap(['#3a3', '#d22']), vmin=0, vmax=1)
ax[0, 1].set_title('(b) same terrain: GBPlanner rule, slope > 30° on 0.5 m grid')
D = np.full(Tc.shape + (3,), 0.92); D[ok] = 0.75; D[cute_h & ~gbp_h] = (1, .55, 0); D[gbp_h & ~cute_h] = (.2, .3, 1); D[cute_h & gbp_h] = (.8, 0, 0)
ax[1, 0].imshow(D, origin='lower', extent=ext); ax[1, 0].set_title('(c) disagreement: orange = CUTE only (>0.3), blue = GBP only, red = both')
ax[1, 1].imshow(Tg, origin='lower', extent=extg, cmap=ListedColormap(['#3a3', '#d22']), vmin=0, vmax=1)
ax[1, 1].set_title('(d) GBPlanner run: its own map, slope > 30°')
for a, g in ((ax[0, 0], gc), (ax[0, 1], gc), (ax[1, 0], gc), (ax[1, 1], gg)):
    a.plot(g[:, 1], g[:, 2], 'c-', lw=1); a.set_aspect('equal'); a.set_xlabel('x [m]'); a.set_ylabel('y [m]')
plt.tight_layout(); plt.savefig('trav_compare.png', dpi=110)
