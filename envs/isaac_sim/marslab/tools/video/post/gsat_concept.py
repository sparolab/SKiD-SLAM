# Concept figure: ground as plane + sine waves, rocks measured perpendicular to it, slope as a feature.
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
x = np.linspace(0, 24, 400)
plane = 0.18 * x; w1 = 1.1 * np.sin(2 * np.pi * x / 24); w2 = 0.35 * np.sin(2 * np.pi * 2 * x / 24 + 1.0); g = plane + w1 + w2
ROCKS = [(5.0, 1.0), (13.5, 1.3), (19.5, 0.9)]
def ground(ax, show_rocks=True, perpendicular=False):
    ax.fill_between(x, g.min() - 1.5, g, color='#e3c6a3', lw=0); ax.plot(x, g, color='#8a5a2b', lw=2.5)
    if not show_rocks: return
    for xc, hh in ROCKS:
        i = np.argmin(abs(x - xc)); sl = np.arctan(np.gradient(g, x)[i]); n = np.array([-np.sin(sl), np.cos(sl)]); tv = np.array([np.cos(sl), np.sin(sl)]); b = np.array([xc, g[i]])
        pts = [b - 0.9 * tv - 0.1 * n, b - 0.5 * tv + hh * n, b + 0.6 * tv + 0.9 * hh * n, b + 1.0 * tv - 0.1 * n]
        ax.add_patch(Polygon(pts, fc='#5b4636', ec='k', lw=1, zorder=3))
        if perpendicular:
            a, e = b + 1.6 * tv, b + 1.6 * tv + hh * n
            ax.annotate('', e, a, arrowprops=dict(arrowstyle='<->', color='#d9480f', lw=2)); ax.text(*(e + 0.25 * tv), 'h', color='#d9480f', fontsize=15, weight='bold')
fig, axs = plt.subplots(1, 3, figsize=(19, 5.6), dpi=120)
# 1: flat-ground assumption
ax = axs[0]; ground(ax)
ax.axhline(g.min() + 0.2, color='#1c7ed6', ls='--', lw=2); ax.text(0.3, g.min() + 0.45, 'flat ground assumed', color='#1c7ed6', fontsize=12)
for xc, hh in ROCKS:
    i = np.argmin(abs(x - xc)); top = g[i] + hh
    ax.annotate('', (xc + 1.4, top), (xc + 1.4, g.min() + 0.2), arrowprops=dict(arrowstyle='<->', color='#1c7ed6', lw=1.5))
ax.text(12, g.max() + 1.6, 'rock "height" = slope + rock:\nbare high ground looks like a rock', ha='center', fontsize=12, color='#1c7ed6')
ax.set_title('Before: height from a flat plane', fontsize=15, weight='bold')
# 2: plane + sines
ax = axs[1]; ground(ax, show_rocks=True)
off = g.min() - 0.9
ax.plot(x, off - 1.6 + 0.0 * x + (plane - plane.mean()) * 0.0, alpha=0)
y0 = g.max() + 4.6
ax.plot(x, y0 + (plane - plane.mean()) * 0.5, color='#1c7ed6', lw=2.5); ax.text(24.4, y0 + 1.1, 'tilted plane', color='#1c7ed6', fontsize=12, va='center')
ax.plot(x, y0 - 2.6 + w1 * 0.8, color='#2f9e44', lw=2.5); ax.text(24.4, y0 - 2.6, 'sine, 24 m', color='#2f9e44', fontsize=12, va='center')
ax.plot(x, y0 - 4.8 + w2 * 1.3, color='#ae3ec9', lw=2.5); ax.text(24.4, y0 - 4.8, 'sine, 12 m', color='#ae3ec9', fontsize=12, va='center')
for yy in (y0 - 1.3, y0 - 3.7): ax.text(-1.4, yy, '+', fontsize=20, weight='bold', va='center')
ax.text(-1.4, g.max() - 0.3, '=', fontsize=20, weight='bold', va='center')
ax.plot(x, g, color='#f76707', lw=3.2, zorder=4); ax.text(0.3, g[0] + 0.7, 'fitted ground', color='#f76707', fontsize=12, weight='bold')
ax.text(12, g.min() - 1.0, 'fit to the lowest points; rocks ignored', ha='center', fontsize=11.5, color='#555')
ax.set_title('Ours: ground = plane + sine waves', fontsize=15, weight='bold')
# 3: perpendicular height + slope
ax = axs[2]; ground(ax, perpendicular=True); ax.plot(x, g, color='#f76707', lw=3.2)
i = np.argmin(abs(x - 9.5)); sl = np.arctan(np.gradient(g, x)[i]); b = np.array([x[i], g[i]])
ax.plot([b[0], b[0] + 3.2], [b[1], b[1]], color='#495057', lw=1.5); ax.plot([b[0], b[0] + 3.2 * np.cos(sl)], [b[1], b[1] + 3.2 * np.sin(sl)], color='#495057', lw=1.5)
arc = np.linspace(0, sl, 30); ax.plot(b[0] + 2.2 * np.cos(arc), b[1] + 2.2 * np.sin(arc), color='#495057', lw=1.5)
ax.text(b[0] + 2.5, b[1] + 0.35, f'slope {np.degrees(sl):.0f}$^\\circ$', fontsize=12, color='#495057')
ax.text(12, g.max() + 1.6, 'h: rock height, measured perpendicular to the ground\nslope: extra input; > 25$^\\circ$ is blocked', ha='center', fontsize=12, color='#d9480f')
ax.set_title('Ours: rock height h + ground slope', fontsize=15, weight='bold')
for a in axs:
    a.set_xlim(-2, 28.5); a.set_ylim(g.min() - 1.6, g.max() + 6.2); a.set_aspect('equal'); a.axis('off')
plt.tight_layout(); plt.savefig('viz/gsat_concept.png', facecolor='white'); print('ok')
