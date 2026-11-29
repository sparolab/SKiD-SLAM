import numpy as np, cv2
d = np.load('viz/gsat_cmp/acc.npz'); lo, res = d['lo'], float(d['res']); c = np.load('viz/gsat_best.npy')
rocks = np.load('main_crater_rocks.npy'); half = 9.0; SC = 8
def color(cost):
    q = np.clip(cost / 0.8, 0, 1); img = np.zeros(cost.shape + (3,), np.uint8)
    img[..., 2] = (255 * np.clip(2 * q, 0, 1)).astype(np.uint8); img[..., 1] = (255 * np.clip(2 - 2 * q, 0, 1)).astype(np.uint8); img[..., 0] = 40
    img[cost >= 0.4] = (40, 30, 230); img[~np.isfinite(cost)] = (35, 35, 35); return img
i0, i1 = int((c[1] - half - lo[1]) / res), int((c[1] + half - lo[1]) / res); j0, j1 = int((c[0] - half - lo[0]) / res), int((c[0] + half - lo[0]) / res)
panels = []
for key, name in (('raw', 'Original GSAT (raw input)'), ('ours', 'Ours (ground tangent + slope)')):
    A = d[key][i0:i1, j0:j1]; img = cv2.resize(color(A)[::-1], None, fx=SC, fy=SC, interpolation=cv2.INTER_NEAREST); H = img.shape[0]
    b = A >= 0.4
    for x, y, z, sx, sy, sz in rocks[(abs(rocks[:, 0] - c[0]) < half + 2) & (abs(rocks[:, 1] - c[1]) < half + 2) & (rocks[:, 5] >= 0.3)]:
        u = int((x - (c[0] - half)) / res * SC); v = int(H - (y - (c[1] - half)) / res * SC)
        cv2.ellipse(img, (u, v), (int(sx / 2 / res * SC), int(sy / 2 / res * SC)), 0, 0, 360, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(img, f'{sz:.1f} m', (u + int(sx / 2 / res * SC) + 4, v), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    for k in range(0, H, int(2 / res * SC)): cv2.line(img, (k, 0), (k, H), (70, 70, 70), 1); cv2.line(img, (0, k), (H, k), (70, 70, 70), 1)
    bar = np.zeros((48, img.shape[1], 3), np.uint8); cv2.putText(bar, name, (12, 33), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
    panels.append(np.vstack([bar, img]))
fr = np.hstack([panels[0], np.zeros((panels[0].shape[0], 10, 3), np.uint8), panels[1]])
leg = np.zeros((44, fr.shape[1], 3), np.uint8)
cv2.putText(leg, f'{2*half:.0f} x {2*half:.0f} m, grid 2 m.  red fill: blocked (cost >= 0.4), green: free, white: GT rocks with height', (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (220, 220, 220), 1, cv2.LINE_AA)
cv2.imwrite('viz/gsat_best_scene.png', np.vstack([fr, leg])); print(fr.shape)
