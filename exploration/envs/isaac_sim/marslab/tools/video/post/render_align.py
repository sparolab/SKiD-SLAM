# RViz-like replay of SKiD-SLAM map fusion: each robot's keyframe clouds and track drawn in robot0's frame with the
# inter-robot transform SKiD had estimated at that time (identity before the first one, so unaligned maps overlap
# at the origin; then they move into place). Transforms and their times come from the mapFusion log ("frame
# transform to robot0 from N loops"); log wall time -> sim time is linear over the run.
#   render_align.py KF.npz SKID_DIR SKID_LOG OUT_DIR "title"
import sys, os, re, numpy as np, cv2
kf = np.load(sys.argv[1]) if sys.argv[1] != '-' else None; sd, logf, out, title = sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5]
os.makedirs(out, exist_ok=True)
ROB = [('robot0', 'rover'), ('robot1', 'rover2'), ('robot2', 'rover3')]
COL = {'robot0': (255, 140, 60), 'robot1': (90, 200, 60), 'robot2': (40, 150, 255)}      # BGR
LID = np.array([0.45, 0.25, 2.2])
def Rq(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
# own-frame keyframe clouds: SKiD's own keyframe poses at the recorder's keyframe times
own = {}
BAGS = [np.load(p) for p in sys.argv[6:]]   # optional bag_extract.py npz files: SKiD keyframe clouds (base_link)
for rid, rv in ROB:
    P = np.loadtxt(f'{sd}/{rid}_keyframes.txt')
    if BAGS:
        key = f'{rid}__skid_slam__mapping__keyframe_cloud'; t, clouds = [], []
        for B in BAGS:
            if key + '__t' not in B.files: continue
            t += list(B[key + '__t'][:, 0]); clouds += np.split(B[key + '__pts'], np.cumsum(B[key + '__n'])[:-1])
        t = np.array(t); off = np.zeros(3)
    else:
        t = kf[f'{rv}_t']; clouds = np.split(kf[f'{rv}_pts'], np.cumsum(kf[f'{rv}_n'])[:-1]); off = LID
    items = []
    for k in range(len(t)):
        j = int(np.argmin(abs(P[:, 0] - t[k])))
        if abs(P[j, 0] - t[k]) > 3: continue
        p = clouds[k].astype(float); p = p[np.hypot(p[:, 0], p[:, 1]) < 30]
        p = p[np.unique(np.floor(p / 0.8).astype(int), axis=0, return_index=True)[1]]
        w = (p + off) @ Rq(*P[j, 4:8]).T + P[j, 1:4]
        items.append((t[k], w))
    own[rid] = (P, items)
# transform events from the log
wall = [float(m) for m in re.findall(r'\[(17\d{8}\.\d+)\]', open(logf, errors='ignore').read())]
w0, w1 = min(wall), max(wall); T_end = max(P[-1, 0] for P, _ in own.values())
ev = {rid: [] for rid, _ in ROB}
CLK = np.load(os.environ['CLOCK'])['clock'] if os.environ.get('CLOCK') else None   # (wall, sim) pairs: exact times
pat = re.compile(r'\[(17\d{8}\.\d+)\].*\[(robot\d)\] frame transform to robot0 from (\d+) loops: x (\S+) y (\S+) z (\S+) yaw (\S+) deg')
for line in open(logf, errors='ignore'):
    m = pat.search(line)
    if m:
        ts = np.interp(float(m.group(1)), CLK[:, 0], CLK[:, 1]) if CLK is not None else (float(m.group(1)) - w0) / (w1 - w0) * T_end
        ev[m.group(2)].append((ts, int(m.group(3)), *map(float, m.group(4, 5, 6, 7))))
def T_at(rid, t):
    """(x, y, yaw, n_loops, blend) of robot rid's transform at sim time t (6 s ease into each new estimate)."""
    e = [v for v in ev[rid] if v[0] <= t]
    if not e: return 0, 0, 0, 0
    cur = e[-1]; prev = e[-2] if len(e) > 1 else (0, 0, 0, 0, 0, 0)
    a = min(1, (t - cur[0]) / 6.0); a = a * a * (3 - 2 * a)
    yaw0, yaw1 = np.radians(prev[5]), np.radians(cur[5]); dy = (yaw1 - yaw0 + np.pi) % (2 * np.pi) - np.pi
    return prev[2] + a * (cur[2] - prev[2]), prev[3] + a * (cur[3] - prev[3]), yaw0 + a * dy, cur[1]
def apply(T, p):
    c, s = np.cos(T[2]), np.sin(T[2]); return np.c_[c * p[:, 0] - s * p[:, 1] + T[0], s * p[:, 0] + c * p[:, 1] + T[1]]
# view: the final (aligned) maps and tracks
pts = []
for rid, _ in ROB:
    P, items = own[rid]; Tf = T_at(rid, 1e9); pts.append(apply(Tf, P[:, 1:3]))
    for _, w in items[::3]: pts.append(apply(Tf, w[:, :2]))
allp = np.concatenate(pts); lo, hi = allp.min(0), allp.max(0); c = (lo + hi) / 2; half = max(hi - lo) / 2 + 6
N = 1080; S = N / (2 * half)
def pix(p): return np.c_[(p[:, 0] - c[0]) * S + N / 2, N / 2 - (p[:, 1] - c[1]) * S].astype(np.int32)
times = np.arange(0, T_end + 0.25, 0.5); k = 0
for t in times:
    img = np.full((N, N, 3), 17, np.uint8)
    for x in np.arange(np.floor((c[0] - half) / 10) * 10, c[0] + half, 10):      # 10 m grid
        u = int((x - c[0]) * S + N / 2); cv2.line(img, (u, 0), (u, N), (38, 38, 38), 1)
    for y in np.arange(np.floor((c[1] - half) / 10) * 10, c[1] + half, 10):
        v = int(N / 2 - (y - c[1]) * S); cv2.line(img, (0, v), (N, v), (38, 38, 38), 1)
    status = []; draw = []
    for rid, rv in ROB:                      # all clouds first, then all tracks on top
        P, items = own[rid]; T = T_at(rid, t) if rid != 'robot0' else (0, 0, 0, 0)
        cl = [w for tt, w in items if tt <= t]
        if cl:
            q = pix(apply(T, np.concatenate(cl)[:, :2])); ok = (q[:, 0] >= 0) & (q[:, 0] < N) & (q[:, 1] >= 0) & (q[:, 1] < N)
            q = q[ok]; img[q[:, 1], q[:, 0]] = (np.array(COL[rid]) * 0.55).astype(np.uint8)
        draw.append((rid, P[P[:, 0] <= t, 1:3], T))
        if rid == 'robot0': status.append((rid, 'reference frame', COL[rid]))
        else: status.append((rid, f'aligned to robot0 ({T[3]} loops)' if T[3] else 'not aligned (own frame)', COL[rid]))
    for rid, tr, T in draw:
        if len(tr) > 1:
            q = pix(apply(T, tr)); cv2.polylines(img, [q], False, (0, 0, 0), 6, cv2.LINE_AA); cv2.polylines(img, [q], False, COL[rid], 3, cv2.LINE_AA)
        if len(tr):
            q = pix(apply(T, tr[-1:]))[0]; cv2.circle(img, tuple(q), 9, (255, 255, 255), -1, cv2.LINE_AA); cv2.circle(img, tuple(q), 6, COL[rid], -1, cv2.LINE_AA)
            tx = q[0] + 12 if q[0] < N - 90 else q[0] - 80
            cv2.putText(img, rid, (tx, q[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.rectangle(img, (0, 0), (N, 44), (0, 0, 0), -1)
    cv2.putText(img, f'{title}   t = {t:5.1f} s', (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 1, cv2.LINE_AA)
    for i, (rid, s, col) in enumerate(status):
        y = N - 20 - 28 * (len(status) - 1 - i); cv2.circle(img, (24, y - 6), 7, col, -1, cv2.LINE_AA)
        cv2.putText(img, f'{rid} ({dict(ROB)[rid]}): {s}', (40, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1, cv2.LINE_AA)
    cv2.imwrite(f'{out}/{k:05d}.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 92]); k += 1
print(k, 'frames', {r: len(v) for r, v in ev.items()}, 'first', {r: round(v[0][0], 1) for r, v in ev.items() if v})
