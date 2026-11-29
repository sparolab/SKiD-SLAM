# Overhead MarsLab frames (MARSLAB_TOPCAM 50,20,160,90,1920,1080: 6 px/m, image right = +x, top = +y) with GT
# tracks and rover markers, brightened, cropped to the region the rovers cover; the part of that region outside
# the camera's view is dark.   top_overlay.py FRAMES_DIR GT.npz OUT_DIR [T_END_S]
import sys, os, glob, numpy as np, cv2
fd, gtf, out = sys.argv[1], sys.argv[2], sys.argv[3]; t_end = float(sys.argv[4]) if len(sys.argv) > 4 else 1e9
BG = cv2.imread(sys.argv[5]) if len(sys.argv) > 5 else None   # top_bg2.py output, camera pixels from (-700, -700)
AL = np.load(sys.argv[6]).astype(np.float32)[..., None] if len(sys.argv) > 6 else None   # its feather alpha
BU0, BV0 = -700, -700
os.makedirs(out, exist_ok=True)
g = np.load(gtf); R = ['rover', 'rover2', 'rover3']
COL = {'rover': (255, 127, 42), 'rover2': (107, 178, 33), 'rover3': (26, 140, 255)}   # BGR
import os, math
_c = [float(v) for v in os.environ.get('TOPCAM', '50,20,160,90,1920,1080').split(',')]
CX, CY, S = _c[0], _c[1], (_c[4] / 2) / (_c[2] * math.tan(math.radians(_c[3] / 2)))
def px(x, y): return 960 + (x - CX) * S, 540 - (y - CY) * S
allp = np.concatenate([g[r][:, 1:3] for r in R])
x0, y0 = allp.min(0) - 15; x1, y1 = allp.max(0) + 15
X0, Y1 = px(x0, y1); X1, Y0 = px(x1, y0)          # canvas bounds in camera pixels (may exceed the image)
X0, Y1, X1, Y0 = int(X0), int(Y1), int(X1), int(Y0)
W, H = X1 - X0, Y0 - Y1; W -= W % 2; H -= H % 2
files = sorted(glob.glob(f'{fd}/*.jpg')); t0 = None
lut = np.clip(((np.arange(256) / 255.0) ** 0.6) * 255 * 1.15, 0, 255).astype(np.uint8)
k = 0
for f in files:
    t = int(os.path.basename(f)[:-4]) / 1000.0
    if t0 is None: t0 = t
    if t - t0 > t_end: break
    img = cv2.LUT(cv2.imread(f), lut)
    sx0, sy0 = max(0, X0), max(0, Y1); sx1, sy1 = min(1920, X0 + W), min(1080, Y1 + H)
    if BG is not None:
        bgc = BG[Y1 - BV0:Y1 - BV0 + H, X0 - BU0:X0 - BU0 + W].astype(np.float32)
        a = AL[Y1 - BV0:Y1 - BV0 + H, X0 - BU0:X0 - BU0 + W]
        cam = np.zeros_like(bgc); cam[sy0 - Y1:sy1 - Y1, sx0 - X0:sx1 - X0] = img[sy0:sy1, sx0:sx1]
        can = np.clip(bgc * (1 - a) + cam * a, 0, 255).astype(np.uint8)
    else:
        can = np.full((H, W, 3), 28, np.uint8)
        can[sy0 - Y1:sy1 - Y1, sx0 - X0:sx1 - X0] = img[sy0:sy1, sx0:sx1]
        cv2.rectangle(can, (sx0 - X0, sy0 - Y1), (sx1 - X0 - 1, sy1 - Y1 - 1), (90, 90, 90), 1)
    for r in R:
        a = g[r]; m = a[:, 0] <= t
        if m.sum() < 2: continue
        p = np.array([px(x, y) for x, y in a[m][::5, 1:3]] + [px(*a[m][-1, 1:3])]) - [X0, Y1]
        cv2.polylines(can, [p.astype(np.int32)], False, (0, 0, 0), 6, cv2.LINE_AA)
        cv2.polylines(can, [p.astype(np.int32)], False, COL[r], 3, cv2.LINE_AA)
        c = tuple(p[-1].astype(int)); cv2.circle(can, c, 11, (255, 255, 255), -1, cv2.LINE_AA); cv2.circle(can, c, 8, COL[r], -1, cv2.LINE_AA)
        cv2.putText(can, r, (c[0] + 14, c[1] + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(can, r, (c[0] + 14, c[1] + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.rectangle(can, (0, 0), (W, 40), (0, 0, 0), -1)
    cv2.putText(can, f'Main Crater, 3 rovers   t = {t - t0:5.1f} s', (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(can, 'outside the camera view: rendered from the GT terrain' if BG is not None else 'dark: outside the overhead camera view', (12, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1, cv2.LINE_AA)
    cv2.imwrite(f'{out}/{k:05d}.jpg', can, [cv2.IMWRITE_JPEG_QUALITY, 92]); k += 1
print(k, 'frames', W, 'x', H)
