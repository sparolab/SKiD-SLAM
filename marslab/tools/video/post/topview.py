# RViz-like top view replay of a fleet run from kf_recorder keyframes (GT poses): growing LiDAR map coloured by
# height, rover tracks and headings. Frames -> viz/top/, last frame -> viz/topview.png.
import sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
d = np.load(sys.argv[1]); title = sys.argv[2]
R = ['rover', 'rover2', 'rover3']; COL = {'rover': '#2a7fff', 'rover2': '#21b26b', 'rover3': '#ff8c1a'}
LID = np.array([0.45, 0.25, 2.2])
def Rq(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
ev = []
for r in R:
    P = np.split(d[f'{r}_pts'], np.cumsum(d[f'{r}_n'])[:-1]); g = d[f'{r}_gt']
    for k in range(len(P)):
        p = P[k][np.hypot(P[k][:, 0], P[k][:, 1]) < 25].astype(float)
        w = (p + LID) @ Rq(g[k, 3:7]).T + g[k, :3]
        ev.append((d[f'{r}_t'][k], r, k, w[::3]))
ev.sort(key=lambda e: e[0])
allp = np.concatenate([e[3] for e in ev]); lo, hi = np.percentile(allp[:, :2], [1, 99], axis=0)
c = (lo + hi) / 2; half = max(hi - lo) / 2 + 8
zlo, zhi = np.percentile(allp[:, 2], [2, 98])
pts = {}; frames = sorted(set(np.linspace(0, len(ev) - 1, 160).astype(int)))
for i, (t, r, k, w) in enumerate(ev):
    pts.setdefault(r, []).append(w)
    if i not in frames: continue
    fig, ax = plt.subplots(figsize=(8, 8), dpi=100); fig.patch.set_facecolor('#111')
    ax.set_facecolor('#111')
    A = np.concatenate([np.concatenate(v) for v in pts.values()])
    ax.scatter(A[:, 0], A[:, 1], c=A[:, 2], s=0.3, cmap='terrain', vmin=zlo, vmax=zhi, linewidths=0)
    for rr in R:
        ts = d[f'{rr}_t']; m = ts <= t
        if not m.any(): continue
        g = d[f'{rr}_gt'][m]
        ax.plot(g[:, 0], g[:, 1], '-', color=COL[rr], lw=2.2, label=rr)
        yaw = np.arctan2(*(Rq(g[-1, 3:7])[[1, 0], 0]))
        ax.arrow(g[-1, 0], g[-1, 1], 3 * np.cos(yaw), 3 * np.sin(yaw), width=0.9, color=COL[rr], ec='w', lw=0.8)
    ax.set_xlim(c[0] - half, c[0] + half); ax.set_ylim(c[1] - half, c[1] + half); ax.set_aspect('equal')
    ax.tick_params(colors='#999'); [s.set_color('#444') for s in ax.spines.values()]
    ax.set_title(f'{title}   t = {t:5.0f} s (sim)', color='w'); leg = ax.legend(loc='upper left', facecolor='#222', labelcolor='w')
    plt.tight_layout(); fig.savefig(f'viz/top/f{frames.index(i):04d}.png', facecolor=fig.get_facecolor()); plt.close(fig)
import shutil; shutil.copy(f'viz/top/f{len(frames)-1:04d}.png', 'viz/topview.png')
print('frames', len(frames))
