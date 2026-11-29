# Tone-match top_bg.py's DEM render to the camera: its low frequencies are replaced by the camera frame's,
# extended outward (multi-scale normalized convolution), its fine texture scaled to the camera's contrast; plus
# the feather alpha (60 px) that blends each camera frame into it.   top_bg2.py BG CAM_REF OUT_BG OUT_ALPHA
import sys, cv2, numpy as np
from scipy.ndimage import gaussian_filter
bg = cv2.imread(sys.argv[1]).astype(np.float32)
lut = np.clip(((np.arange(256)/255.0)**0.6)*255*1.15, 0, 255).astype(np.uint8)
cam = cv2.LUT(cv2.imread(sys.argv[2]), lut).astype(np.float32)
oy, ox = 700, 700; H, W = cam.shape[:2]
mask = np.zeros(bg.shape[:2], np.float32); mask[oy:oy+H, ox:ox+W] = 1
full = bg.copy(); full[oy:oy+H, ox:ox+W] = cam
F = 8; sm = cv2.resize(full, None, fx=1 / F, fy=1 / F, interpolation=cv2.INTER_AREA); mk = cv2.resize(mask, None, fx=1 / F, fy=1 / F, interpolation=cv2.INTER_AREA)
lows = np.zeros_like(sm); filled = np.zeros(sm.shape[:2], bool)
for s in (15, 50, 150):
    num = np.stack([gaussian_filter(sm[..., k] * mk, s) for k in range(3)], -1); den = gaussian_filter(mk, s)
    ok = (den > 0.02) & ~filled
    lows[ok] = (num / np.maximum(den, 1e-6)[..., None])[ok]; filled |= ok
low = cv2.resize(lows, (bg.shape[1], bg.shape[0]), interpolation=cv2.INTER_LINEAR)
bglow = np.stack([gaussian_filter(bg[..., k], 40) for k in range(3)], -1); bghigh = bg - bglow
camhigh = cam - np.stack([gaussian_filter(cam[..., k], 40) for k in range(3)], -1)
bghigh *= camhigh.std((0, 1)) / (bghigh[mask == 0].std(0) + 1e-6)
cv2.imwrite(sys.argv[3], np.clip(low + bghigh, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 92])
d = cv2.distanceTransform((mask > 0).astype(np.uint8), cv2.DIST_L2, 5)
np.save(sys.argv[4], np.clip(d / 60.0, 0, 1).astype(np.float16)); print(filled.mean())
