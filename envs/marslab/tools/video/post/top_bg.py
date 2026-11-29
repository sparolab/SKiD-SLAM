# Background for the overhead video where the camera does not see: hillshaded GT DEM + regolith noise + GT rocks,
# coloured to match the (brightened) camera frame. Output covers camera pixels U0..U1, V0..V1 (6 px/m).
import sys, numpy as np, cv2
from scipy.ndimage import map_coordinates, gaussian_filter
grid, rocks_f, ref, out = sys.argv[1:5]; U0, V0, U1, V1 = -700, -700, 2620, 1780
import os, math
_c = [float(v) for v in os.environ.get('TOPCAM', '50,20,160,90,1920,1080').split(',')]
CX, CY, S = _c[0], _c[1], (_c[4] / 2) / (_c[2] * math.tan(math.radians(_c[3] / 2)))
g = np.load(grid); Z = g['Z']; res = float(g['res']); c = Z.shape[0] // 2
u, v = np.meshgrid(np.arange(U0, U1), np.arange(V0, V1))
x = CX + (u - 960) / S; y = CY - (v - 540) / S
z = map_coordinates(Z, [c + y / res, c + x / res], order=1)
gy, gx = np.gradient(z, 1 / S); gy = -gy                     # rows go to -y
az, el = np.radians(90), np.radians(35)                      # sun from +x (scene sun azimuth 90 deg), raised for texture
L = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
n = np.stack([-gx, -gy, np.ones_like(gx)]); n /= np.linalg.norm(n, axis=0)
shade = np.tensordot(L, n, 1); shade = (shade - shade.mean()) / (shade.std() + 1e-6)
rng = np.random.default_rng(0); tex = sum(gaussian_filter(rng.standard_normal(z.shape), s) * w for s, w in [(1, 1.0), (4, 2.5), (20, 5.0), (80, 8.0)])
tex = (tex - tex.mean()) / tex.std()
lut = np.clip(((np.arange(256) / 255.0) ** 0.6) * 255 * 1.15, 0, 255).astype(np.uint8)
cam = cv2.LUT(cv2.imread(ref), lut).reshape(-1, 3).astype(float); mu, sd = cam.mean(0), cam.std(0)
k = 0.35 * shade + 0.75 * tex; k = k / k.std()
img = np.clip(mu[None, None, :] + 0.9 * sd[None, None, :] * k[..., None], 0, 255).astype(np.uint8)
R = np.load(rocks_f); ru, rv = 960 + (R[:, 0] - CX) * S, 540 - (R[:, 1] - CY) * S
dark = np.clip(mu * 0.35, 0, 255).astype(int).tolist()
for i in np.where((ru > U0) & (ru < U1) & (rv > V0) & (rv < V1))[0]:
    ax = (max(1, int(R[i, 3] * S / 2)), max(1, int(R[i, 4] * S / 2)))
    cv2.ellipse(img, (int(ru[i] - U0), int(rv[i] - V0)), ax, float(rng.uniform(0, 180)), 0, 360, dark, -1, cv2.LINE_AA)
cv2.imwrite(out, img, [cv2.IMWRITE_JPEG_QUALITY, 92]); print(img.shape)
