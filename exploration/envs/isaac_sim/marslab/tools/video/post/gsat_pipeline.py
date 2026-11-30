# Overview figure of the modified GSAT input (paper-style pipeline).
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, FancyBboxPatch, FancyArrowPatch, Rectangle
x = np.linspace(0, 24, 400)
plane = 0.22 * x; w1 = 1.0 * np.sin(2 * np.pi * x / 24); w2 = 0.35 * np.sin(2 * np.pi * 2 * x / 24 + 1.0); g = plane + w1 + w2
ROCKS = [(4.5, 1.3), (12.0, 1.6), (19.0, 1.2)]
BROWN, ROCK, OR, BLUE, GREEN, PURP, RED = '#e3c6a3', '#5b4636', '#f76707', '#1c7ed6', '#2f9e44', '#ae3ec9', '#e03131'
fig = plt.figure(figsize=(20, 6.2), dpi=120)
def panel(i, title):
    ax = fig.add_axes([0.012 + i * 0.198, 0.12, 0.18, 0.68]); ax.axis('off')
    fig.patches.append(FancyBboxPatch((0.006 + i * 0.198, 0.05), 0.192, 0.83, boxstyle='round,pad=0.002,rounding_size=0.01', transform=fig.transFigure, fc='#f8f9fa', ec='#adb5bd', lw=1.2, zorder=-1))
    fig.text(0.102 + i * 0.198, 0.84, title, ha='center', va='center', fontsize=14, weight='bold'); return ax
def rocks(ax, gg, perp=False, scale=1.0):
    for xc, hh in ROCKS:
        i = np.argmin(abs(x - xc)); sl = np.arctan(np.gradient(gg, x)[i] * scale); n = np.array([-np.sin(sl), np.cos(sl)]); tv = np.array([np.cos(sl), np.sin(sl)]); b = np.array([xc, gg[i]])
        ax.add_patch(Polygon([b - 1.1 * tv - 0.1 * n, b - 0.6 * tv + hh * n, b + 0.7 * tv + 0.9 * hh * n, b + 1.2 * tv - 0.1 * n], fc=ROCK, ec='k', lw=1, zorder=3))
        if perp:
            a, e = b + 1.9 * tv, b + 1.9 * tv + hh * n
            ax.annotate('', e, a, arrowprops=dict(arrowstyle='<->', color=RED, lw=2.2)); ax.text(*(e + np.array([0.3, -0.2])), 'h', color=RED, fontsize=15, weight='bold')
# 1 input
ax = panel(0, '1. LiDAR scan')
ax.fill_between(x, -1.5, g, color=BROWN, lw=0); ax.plot(x, g, color='#8a5a2b', lw=2); rocks(ax, g)
rng = np.random.default_rng(1)
for xc in np.linspace(0.5, 23.5, 70): i = np.argmin(abs(x - xc)); ax.plot(xc, g[i] + 0.05, '.', color='#343a40', ms=4)
ax.plot(0.2, 6.6, marker=(3, 0, -90), ms=14, color='#343a40'); ax.text(0.9, 6.6, 'rover', va='center', fontsize=11)
ax.set_xlim(-1, 25); ax.set_ylim(-1.5, 8.5)
ax.text(12, -1.1, 'sloped, wavy ground + rocks', ha='center', fontsize=11.5, color='#495057')
# 2 ground fit
ax = panel(1, '2. Fit the ground')
y1, y2, y3 = 7.6, 5.6, 4.0
ax.plot(x, y1 + (plane - plane.mean()) * 0.3, color=BLUE, lw=2.5); ax.text(24.6, y1 + 0.8, 'plane', color=BLUE, fontsize=11.5, va='center')
ax.plot(x, y2 + w1 * 0.8, color=GREEN, lw=2.5); ax.text(24.6, y2, 'sin 24 m', color=GREEN, fontsize=11.5, va='center')
ax.plot(x, y3 + w2 * 1.5, color=PURP, lw=2.5); ax.text(24.6, y3, 'sin 12 m', color=PURP, fontsize=11.5, va='center')
for yy, s in ((6.6, '+'), (4.8, '+'), (2.9, '=')): ax.text(-1.6, yy, s, fontsize=20, weight='bold', va='center', ha='center')
gs = (g - g.min()) * 0.42 + 0.2
ax.fill_between(x, -1.0, gs, color=BROWN, lw=0); ax.plot(x, gs, color=OR, lw=3)
ax.set_xlim(-2.5, 29); ax.set_ylim(-2.6, 8.5)
ax.text(12, -2.3, 'least squares on the lowest points\n(rocks down-weighted)', ha='center', fontsize=11, color='#495057')
# 3 tangent space
ax = panel(2, '3. Flatten: height + slope')
flat = np.zeros_like(x) + 1.0
ax.fill_between(x, -1.5, flat, color=BROWN, lw=0); ax.plot(x, flat, color=OR, lw=3); rocks(ax, flat, perp=True)
i = 160; ax.text(x[i] - 1.5, 4.6, 'per point:', fontsize=11.5)
ax.text(x[i] - 1.5, 3.7, 'h = height above ground', fontsize=11.5, color=RED)
ax.text(x[i] - 1.5, 2.8, '$\\theta$ = ground slope', fontsize=11.5, color='#495057')
# slope icon
bx, by = 1.0, 5.6; ax.plot([bx, bx + 4], [by, by], color='#495057', lw=1.5); ax.plot([bx, bx + 4 * np.cos(0.4)], [by, by + 4 * np.sin(0.4)], color='#495057', lw=2)
arc = np.linspace(0, 0.4, 20); ax.plot(bx + 2.4 * np.cos(arc), by + 2.4 * np.sin(arc), color='#495057'); ax.text(bx + 2.7, by + 0.35, '$\\theta$', fontsize=13)
ax.set_xlim(-1, 25); ax.set_ylim(-1.5, 8.5)
ax.text(12, -1.1, 'rocks stand up; slope kept as input', ha='center', fontsize=11.5, color='#495057')
# 4 GSAT
ax = panel(3, '4. GSAT (retrained)')
ax.set_xlim(0, 10); ax.set_ylim(0, 10)
for j, (lab, col) in enumerate([('x, y', '#495057'), ('h', RED), ('pillar stats', '#495057'), ('slope $\\theta$  (new)', '#495057')]):
    ax.add_patch(FancyBboxPatch((0.3, 7.6 - j * 1.35), 3.6, 1.0, boxstyle='round,pad=0.05', fc='white', ec=col, lw=1.5)); ax.text(2.1, 8.1 - j * 1.35, lab, ha='center', va='center', fontsize=11, color=col)
ax.add_patch(FancyArrowPatch((4.1, 6.0), (5.3, 6.0), arrowstyle='-|>', mutation_scale=16, lw=1.8, color='#495057'))
ax.add_patch(Polygon([(5.5, 3.8), (5.5, 8.2), (8.0, 7.0), (8.0, 5.0)], fc='#d0bfff', ec='#7048e8', lw=1.5)); ax.text(6.75, 6.0, 'GSAT', ha='center', va='center', fontsize=12, weight='bold')
ax.add_patch(FancyArrowPatch((8.1, 6.0), (9.4, 6.0), arrowstyle='-|>', mutation_scale=16, lw=1.8, color='#495057'))
ax.text(5, 2.4, 'anomaly distance per cell\n(far from "traversed ground" = rock)', ha='center', fontsize=11, color='#495057')
# 5 travel map
ax = panel(4, '5. Travel map for CUTE')
ax.set_xlim(0, 10); ax.set_ylim(0, 10)
cm = matplotlib.colormaps['RdYlGn_r']; yy, xx = np.mgrid[0:12, 0:12]
cost = 0.1 + 0.05 * rng.random((12, 12))
for (cx, cy, r) in ((3, 8, 1.4), (8, 4, 1.8)): cost[(xx - cx) ** 2 + (yy - cy) ** 2 <= r * r] = 0.9
cost[:, 10:] = np.maximum(cost[:, 10:], 0.95)
ax.imshow(cost, extent=[1, 9, 2.2, 9.6], cmap=cm, vmin=0, vmax=1, origin='lower', interpolation='nearest')
ax.add_patch(Rectangle((7.67, 2.2), 1.33, 7.4, fill=False, ec='k', lw=1.5, hatch='//'))
ax.text(5, 1.2, 'rocks: from GSAT     steep (> 25$^\\circ$): rule', ha='center', fontsize=11, color='#495057')
for i in range(4): fig.patches.append(FancyArrowPatch((0.198 + i * 0.198 - 0.004, 0.46), (0.198 + i * 0.198 + 0.010, 0.46), transform=fig.transFigure, arrowstyle='-|>', mutation_scale=22, lw=2.2, color='#343a40'))
plt.savefig('viz/gsat_pipeline.png', facecolor='white'); print('ok')
