# Final single-rover video: pass-2 bystander camera (rover re-driving pass 1's path) | the pass-1 travel map
# (2.5-D mesh, accumulated up to the matching point of pass 1) from the same camera | overlay; overhead below.
#   final_video.py P2_FRAMES P2.npz P1.npz TOP_BIG.jpg OUT_DIR
import sys, os, glob, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import rviz3d as R
fd, p2f, p1f, topf, out = sys.argv[1:6]; os.makedirs(out, exist_ok=True)
p2, p1 = np.load(p2f), np.load(p1f); g2, g1 = p2['gt'], p1['gt']; info, maps, elev = p1['info'], p1['maps'], p1['elev']
lut = np.clip(((np.arange(256) / 255.0) ** 0.6) * 255 * 1.15, 0, 255).astype(np.uint8)
top0 = cv2.imread(topf); TC = (40.0, -15.0, 200.0); S = 960 / TC[2]; OFF = 700
def px(x, y): return int(OFF + 960 + (x - TC[0]) * S), int(OFF + 540 - (y - TC[1]) * S)
F = sorted(glob.glob(f'{fd}/*.jpg')); c0 = cv2.imread(F[0]); R.W, R.H = c0.shape[1], c0.shape[0]
R.FX = (R.W / 2) / np.tan(np.radians(35)); R.CXI, R.CYI = R.W / 2, R.H / 2
G = R.WorldGrid(lo=(-150.0, -150.0), size=(300.0, 300.0)); km = 0; j1 = 0; k = 0
def label(img, s):
    cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1); cv2.putText(img, s, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA); return img
for f in F[:int(os.environ.get('NMAX', len(F)))]:
    t = int(os.path.basename(f)[:-4]) / 1000
    i = np.searchsorted(g2[:, 0], t)
    if i >= len(g2): break
    pose = g2[i, 1:].copy(); pose[2] -= 0.61
    # matching point of pass 1: nearest pass-1 GT sample ahead of the last match (monotonic, 15 s window)
    w = np.arange(j1, min(j1 + 900, len(g1)))
    dd = np.hypot(g1[w, 1] - pose[0], g1[w, 2] - pose[1]); j1 = int(w[np.argmin(dd)]); t1 = g1[j1, 0]
    while km < len(info) and info[km, 0] <= t1: G.add(maps[km].astype(float), elev[km], info[km]); km += 1
    tw, ew, iw = G.window(pose[0], pose[1], 30.0)
    mesh = R.render_mesh(pose, tw[::2, ::2], ew[::2, ::2], (0, 0.4, iw[2] - 0.1, iw[3] - 0.1, iw[4], iw[5]), trail=g2[:i:10, 1:4] - [0, 0, 0.61])
    cam = cv2.LUT(cv2.imread(f), lut); blend = cv2.addWeighted(cam, 0.55, mesh, 0.45, 0)
    row = np.hstack([label(cv2.resize(x, (640, 360)), s) for x, s in ((cam, 'Camera'), (mesh, 'Traversability'), (blend, 'Overlay'))])
    tp = top0.copy(); tr = np.array([px(x, y) for x, y in g2[:i:10, 1:3]], np.int32)
    if len(tr) > 1: cv2.polylines(tp, [tr], False, (0, 0, 0), 6, cv2.LINE_AA); cv2.polylines(tp, [tr], False, (255, 180, 60), 3, cv2.LINE_AA)
    u, v = px(*pose[:2]); cv2.circle(tp, (u, v), 10, (255, 255, 255), -1, cv2.LINE_AA); cv2.circle(tp, (u, v), 7, (255, 140, 40), -1, cv2.LINE_AA)
    cw, ch = 1100, 310; u0 = int(np.clip(u - cw // 2, 0, tp.shape[1] - cw)); v0 = int(np.clip(v - ch // 2, 0, tp.shape[0] - ch))
    bottom = label(cv2.resize(tp[v0:v0 + ch, u0:u0 + cw], (1920, 540)), 'Top view')
    cv2.imwrite(f'{out}/{k:05d}.jpg', np.vstack([row, bottom]), [cv2.IMWRITE_JPEG_QUALITY, 90]); k += 1
print(k, 'frames')
