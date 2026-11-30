import numpy as np, cv2
d = np.load('viz/gsat_cmp/acc.npz'); raw, ours, lo, res = d['raw'], d['ours'], d['lo'], float(d['res'])
rocks = np.load('main_crater_rocks.npy'); NY, NX = raw.shape
rockm = np.zeros(raw.shape, bool)
for x, y, z, sx, sy, sz in rocks[rocks[:, 5] >= 0.3]:
    i0, i1 = int((y - sy/2 - lo[1]) / res), int((y + sy/2 - lo[1]) / res) + 1; j0, j1 = int((x - sx/2 - lo[0]) / res), int((x + sx/2 - lo[0]) / res) + 1
    if i1 <= 0 or j1 <= 0 or i0 >= NY or j0 >= NX: continue
    rockm[max(i0,0):i1, max(j0,0):j1] = True
seen = np.isfinite(raw) & np.isfinite(ours)
for nm, A in (('raw', raw), ('ours', ours)):
    b = A >= 0.4
    print(nm, 'rock cells blocked %.0f%%' % (100 * np.mean(b[seen & rockm])), 'non-rock cells blocked %.2f%%' % (100 * np.mean(b[seen & ~rockm])), 'rock cells seen', (seen & rockm).sum())
gain = ((ours >= 0.4) & ~(raw >= 0.4) & rockm & seen).astype(np.float32) - 2 * ((ours >= 0.4) & ~(raw >= 0.4) & ~rockm & seen).astype(np.float32)
W = int(14 / res); S = cv2.boxFilter(gain, -1, (W, W), normalize=False)
i, j = np.unravel_index(np.argmax(S), S.shape); c = np.array([lo[0] + j * res, lo[1] + i * res]); print('best window center', c, 'score', S[i, j]); np.save('viz/gsat_best.npy', c)
