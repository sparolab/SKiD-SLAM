# Pass-1 (no camera) video: 2.5-D travel-map mesh from the bystander's pose (behind-left, 5 m up) | overhead
# photo with the GT trail and the current planned path; 5 Hz sim, 20 fps.   p1_video.py P1.npz TOP.jpg OUT_DIR
import sys, os, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import rviz3d as R
d = np.load(sys.argv[1]); top0 = cv2.imread(sys.argv[2]); out = sys.argv[3]; os.makedirs(out, exist_ok=True)
gt, info, maps, elev = d['gt'], d['info'], d['maps'], d['elev']; pt = d['path_t']; paths = [d[f'path_{i}'] for i in range(len(pt))]
R.W, R.H = 960, 540; R.FX = (R.W / 2) / np.tan(np.radians(35)); R.CXI, R.CYI = R.W / 2, R.H / 2
# TOP.jpg: top_bg2-style canvas, camera pixels from (-700, -700), already brightened
TC = (40.0, -15.0, 200.0); TW, TH = top0.shape[1], top0.shape[0]; S = 960 / TC[2]; OFF = 700
def px(x, y): return int(OFF + 960 + (x - TC[0]) * S), int(OFF + 540 - (y - TC[1]) * S)
G = R.WorldGrid(lo=(-150.0, -150.0), size=(300.0, 300.0)); km = 0; k = 0
for t in np.arange(gt[0, 0] + 1, gt[-1, 0], 0.2):
    while km < len(info) and info[km, 0] <= t: G.add(maps[km].astype(float), elev[km], info[km]); km += 1
    i = np.searchsorted(gt[:, 0], t); pose = gt[i, 1:].copy(); pose[2] -= 0.61
    j = np.searchsorted(pt, t) - 1; path = paths[j] if j >= 0 else None
    tw, ew, iw = G.window(pose[0], pose[1], 30.0)
    pz = None if path is None or len(path) < 2 else np.c_[path, np.full(len(path), pose[2] + 0.3)]
    mesh = R.render_mesh(pose, tw[::2, ::2], ew[::2, ::2], (0, 0.4, iw[2] - 0.1, iw[3] - 0.1, iw[4], iw[5]), trail=gt[:i:10, 1:4] - [0, 0, 0.61])
    tp = top0.copy(); tr = np.array([px(x, y) for x, y in gt[:i:10, 1:3]], np.int32)
    if len(tr) > 1: cv2.polylines(tp, [tr], False, (0, 0, 0), 6, cv2.LINE_AA); cv2.polylines(tp, [tr], False, (255, 180, 60), 3, cv2.LINE_AA)
    u, v = px(*pose[:2]); cv2.circle(tp, (u, v), 9, (255, 255, 255), -1, cv2.LINE_AA); cv2.circle(tp, (u, v), 6, (255, 140, 40), -1, cv2.LINE_AA)
    h = 540; c = 340; v0 = int(np.clip(v - c, 0, TH - 2 * c)); u0 = int(np.clip(u - c, 0, TW - 2 * c))
    crop = cv2.resize(tp[v0:v0 + 2 * c, u0:u0 + 2 * c], (h, h))
    frame = np.hstack([mesh, np.zeros((h, 6, 3), np.uint8), crop])
    cv2.rectangle(frame, (0, 0), (frame.shape[1], 30), (0, 0, 0), -1)
    cv2.putText(frame, f'Main Crater, one rover (CUTE + GSAT)   t = {t - gt[0, 0]:5.1f} s   left: travel map 2.5-D (green free, red blocked), right: overhead with the rover track', (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imwrite(f'{out}/{k:05d}.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90]); k += 1
print(k, 'frames', frame.shape)
