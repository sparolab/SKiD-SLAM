# Schematic overview: GSAT input before (raw height) and after (ground-tangent height + slope, slope rule).
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Polygon, FancyArrowPatch
fig, ax = plt.subplots(figsize=(17, 8.6), dpi=120); ax.set_xlim(0, 170); ax.set_ylim(0, 88); ax.axis('off')
C_OLD, C_NEW, C_BOX = '#9aa4b1', '#e07b39', '#f4f1ec'
def box(x, y, w, h, title, body, col):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.6,rounding_size=1.5', fc=C_BOX, ec=col, lw=2.2))
    ax.text(x + w / 2, y + h - 2.6, title, ha='center', va='top', fontsize=11.5, weight='bold')
    ax.text(x + w / 2, y + h - 7.2, body, ha='center', va='top', fontsize=9.6, linespacing=1.35)
def arrow(x0, y0, x1, y1, col='#444'):
    ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), arrowstyle='-|>', mutation_scale=16, lw=1.8, color=col))
def terrain(x0, y0, flat):
    """Small cross-section: ground (sloped and curved, or flattened) with two rocks."""
    t = np.linspace(0, 1, 100); W, Hh = 30, 22
    g = (0.15 + 0.55 * t + 0.12 * np.sin(2 * np.pi * t)) * (0 if flat else 1)
    gy = y0 + 3 + g * Hh * 0.75
    ax.fill_between(x0 + t * W, y0, gy, color='#d9b48f', lw=0); ax.plot(x0 + t * W, gy, color='#8a5a2b', lw=2)
    for tc, rh in ((0.25, 4.0), (0.78, 4.0)):
        i = int(tc * 99); bx, by = x0 + tc * W, gy[i]
        slope = 0 if flat else np.arctan2(gy[min(i + 1, 99)] - gy[max(i - 1, 0)], (2 / 99) * W)
        nx, ny = -np.sin(slope), np.cos(slope); tx, ty = np.cos(slope), np.sin(slope)
        pts = [(bx - 2.2 * tx, by - 2.2 * ty), (bx - 1.2 * tx + rh * nx, by - 1.2 * ty + rh * ny), (bx + 1.4 * tx + rh * 0.9 * nx, by + 1.4 * ty + rh * 0.9 * ny), (bx + 2.4 * tx, by + 2.4 * ty)]
        ax.add_patch(Polygon(pts, fc='#5b4636', ec='k', lw=1))
        if flat:
            ax.annotate('', (bx + 3.6, by + rh), (bx + 3.6, by), arrowprops=dict(arrowstyle='<->', color=C_NEW, lw=1.6)); ax.text(bx + 4.4, by + rh / 2, 'h', color=C_NEW, fontsize=11, weight='bold', va='center')
    if not flat:
        for zz in np.arange(y0 + 4, y0 + Hh + 2, 4): ax.plot([x0, x0 + W], [zz, zz], ls=':', color=C_OLD, lw=1)
        ax.annotate('', (x0 - 1.5, y0 + Hh + 1), (x0 - 1.5, y0 + 1), arrowprops=dict(arrowstyle='->', color=C_OLD, lw=1.6)); ax.text(x0 - 3.2, y0 + Hh / 2, 'z', color='#555', fontsize=11, weight='bold')
        ax.text(x0 + W / 2, y0 - 3.2, 'rock low on the slope has the same z\nas bare ground higher up', ha='center', va='top', fontsize=9, color='#555')
    else:
        ax.plot([x0, x0 + W], [y0 + 3, y0 + 3], color=C_NEW, lw=1, ls='--')
        ax.text(x0 + W / 2, y0 - 3.2, 'ground flattened (slope kept as a feature):\nrocks = height above the local ground', ha='center', va='top', fontsize=9, color='#555')
# Before
ax.text(2, 83, 'Before: original GSAT', fontsize=15, weight='bold', color='#555')
terrain(6, 56, flat=False)
box(42, 56, 26, 20, 'LiDAR scan', 'drop < 2.5 m (rover body)\nlevel roll / pitch\ncrop 24 x 24 m, |z| <= 2 m', C_OLD)
box(74, 56, 26, 20, 'Pillar features (7)', 'x, y, z (sensor height)\n+ offsets to pillar centre\n+ z spread', C_OLD)
box(106, 56, 26, 20, 'GSAT (one-class)', 'distance from the\n"traversed terrain" centre\nper 0.15 m cell', C_OLD)
box(138, 56, 28, 20, 'Travel map (CUTE)', 'cost = 0.4 x dist / radius\nblocked if cost >= 0.4\nslope: not modelled', C_OLD)
for a, b in ((68.8, 74), (100.8, 106), (132.8, 138)): arrow(a, 66, b - 0.6, 66)
# After
ax.text(2, 46, 'After: ours (tangent + slope, e29) + 25 deg rule', fontsize=15, weight='bold', color=C_NEW)
terrain(6, 12, flat=True)
box(42, 5, 26, 30, 'Ground surface fit', 'per scan, 24 m window:\nplane + sin/cos (k = 1, 2)\nfitted to 10th-pct height\nof 1 m cells, rocks\ndown-weighted (4 passes)', C_NEW)
box(74, 5, 26, 30, 'Pillar features (8)', 'x, y, h (height above the\nsurface, along its normal)\n+ offsets, h spread\n+ slope / 30 deg  (new)', C_NEW)
box(106, 5, 26, 30, 'GSAT, retrained', 'same data, 40 epochs\nbest validation: e29\n\nrocks AUROC 0.935 -> 0.954\non slopes 0.907 -> 0.947', C_NEW)
box(138, 5, 28, 30, 'Travel map (CUTE)', 'cost from GSAT as before\n+ rule: surface slope\n  > 25 deg -> blocked\n\nrock cells blocked 64 -> 79%\nfalse blocks 0.59 -> 0.26%', C_NEW)
for a, b in ((68.8, 74), (100.8, 106), (132.8, 138)): arrow(a, 20, b - 0.6, 20, C_NEW)
ax.add_patch(FancyArrowPatch((55, 36.2), (152, 36.2), connectionstyle='arc3,rad=-0.06', arrowstyle='-|>', mutation_scale=14, lw=1.4, color=C_NEW, ls='--'))
ax.text(103, 39.6, 'surface slope -> 25 deg rule (GSAT learns rocks, not slope: the rovers drove slopes in its training data)', ha='center', fontsize=9.2, color=C_NEW, bbox=dict(fc='white', ec='none', pad=1))
plt.savefig('viz/gsat_overview.png', bbox_inches='tight', facecolor='white'); print('ok')
