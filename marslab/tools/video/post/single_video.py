# Single-rover video: [bystander camera | same-view 2.5-D travel-map mesh | overlay] over the overhead camera
# (cropped around the rover, GT trail).   single_video.py FRAMES_DIR TOP_DIR SINGLE.npz OUT_DIR
import sys, os, glob, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import rviz3d as R
fd, td, npz, out = sys.argv[1:5]; os.makedirs(out, exist_ok=True)
d = np.load(npz); gt = d['gt']; info = d['info']; maps, elev = d['maps'], d['elev']
lut = np.clip(((np.arange(256) / 255.0) ** 0.6) * 255 * 1.15, 0, 255).astype(np.uint8)
TOP = sorted(glob.glob(f'{td}/*.jpg')); tt = np.array([int(os.path.basename(f)[:-4]) / 1000 for f in TOP])
TC = (40.0, -15.0, 200.0)
_t0 = cv2.imread(TOP[0]); TW, TH = _t0.shape[1], _t0.shape[0]; S = (TW / 2) / TC[2]     # 90 deg hfov
_c0 = cv2.imread(sorted(glob.glob(f'{fd}/*.jpg'))[0]); R.W, R.H = _c0.shape[1], _c0.shape[0]
R.FX = (R.W / 2) / np.tan(np.radians(35)); R.CXI, R.CYI = R.W / 2, R.H / 2
G = R.WorldGrid(lo=(-200.0, -200.0), size=(400.0, 400.0)); kmap = 0; k = 0   # default 260 m grid ended at x=140
def pose_at(t):
    i = np.searchsorted(gt[:, 0], t); i = np.clip(i, 1, len(gt) - 1); a = (t - gt[i - 1, 0]) / max(gt[i, 0] - gt[i - 1, 0], 1e-6)
    p = gt[i - 1, 1:].copy(); p[:3] = gt[i - 1, 1:4] * (1 - a) + gt[i, 1:4] * a
    p[2] -= 0.61   # GT is base_link_gt, 0.61 m above Body_Chassis (where the camera is mounted and the map's odometry is)
    return p, i
def label(img, s):
    cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1); cv2.putText(img, s, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA); return img
for f in sorted(glob.glob(f'{fd}/*.jpg')):
    t = int(os.path.basename(f)[:-4]) / 1000
    if t > gt[-1, 0]: break
    while kmap < len(info) and info[kmap, 0] <= t: G.add(maps[kmap].astype(float), elev[kmap], info[kmap]); kmap += 1
    pose, i = pose_at(t)
    tw, ew, iw = G.window(pose[0], pose[1], 30.0)
    mesh = R.render_mesh(pose, tw[::2, ::2], ew[::2, ::2], (0, 0.4, iw[2] - 0.1, iw[3] - 0.1, iw[4], iw[5]), trail=gt[:i:10, 1:4])
    cam = cv2.LUT(cv2.imread(f), lut); blend = cv2.addWeighted(cam, 0.55, mesh, 0.45, 0)
    row = [label(cv2.resize(x, (640, 360)), s) for x, s in ((cam, 'bystander camera'), (mesh, os.environ.get('MAPLABEL', 'CUTE travel map, 2.5-D (same view)')), (blend, 'overlay'))]
    top_row = np.hstack(row)
    j = int(np.argmin(abs(tt - t))); tp = cv2.LUT(cv2.imread(TOP[j]), lut)
    u = int(TW / 2 + (pose[0] - TC[0]) * S); v = int(TH / 2 - (pose[1] - TC[1]) * S)
    tr = np.c_[TW / 2 + (gt[:i:5, 1] - TC[0]) * S, TH / 2 - (gt[:i:5, 2] - TC[1]) * S].astype(np.int32)
    if len(tr) > 1: cv2.polylines(tp, [tr], False, (0, 0, 0), 5, cv2.LINE_AA); cv2.polylines(tp, [tr], False, (255, 180, 60), 2, cv2.LINE_AA)
    cv2.circle(tp, (u, v), 7, (255, 255, 255), -1, cv2.LINE_AA); cv2.circle(tp, (u, v), 5, (255, 140, 40), -1, cv2.LINE_AA)
    tp = cv2.resize(tp, (1920, int(TH * 1920 / TW))); sc = 1920 / TW; v = int(v * sc)
    v0 = int(np.clip(v - 270, 0, tp.shape[0] - 540)); bottom = label(tp[v0:v0 + 540], f'overhead camera (200 m)   t = {t:5.1f} s')
    cv2.imwrite(f'{out}/{k:05d}.jpg', np.vstack([top_row, bottom]), [cv2.IMWRITE_JPEG_QUALITY, 90]); k += 1
print(k, 'frames')
