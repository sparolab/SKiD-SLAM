# RViz-like 3-D render of CUTE's travel map (elevation tiles coloured by traversability) from the bystander camera's
# pose (rover GT pose x mount), plus the robot box, its trail and the planned path.
import numpy as np, cv2
W, H = 1280, 720; FX = (W / 2) / np.tan(np.radians(35)); CXI, CYI = W / 2, H / 2
MOUNT_T = np.array([-9.0, 4.0, 5.0]); MOUNT_RPY = np.radians([0.0, 25.0, -24.0])
def Rq(x, y, z, w): return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
RM = rpy(*MOUNT_RPY)
def camera(pose):
    """pose: x, y, z, qx, qy, qz, qw (chassis in world) -> camera position and world->mount rotation."""
    Rb = Rq(*pose[3:7]); return pose[:3] + Rb @ MOUNT_T, (Rb @ RM).T
def project(P, cam):
    c, Rwm = cam; q = (P - c) @ Rwm.T   # mount frame: x forward, y left, z up
    z = q[..., 0]; u = CXI - FX * q[..., 1] / np.maximum(z, 1e-3); v = CYI - FX * q[..., 2] / np.maximum(z, 1e-3)
    return np.stack([u, v], -1), z
def cost_color(c):
    q = np.clip(c / 0.8, 0, 1); col = np.zeros(c.shape + (3,), np.uint8)
    col[..., 2] = (255 * np.clip(2 * q, 0, 1)); col[..., 1] = (255 * np.clip(2 - 2 * q, 0, 1)); col[..., 0] = 40
    col[c >= 0.4] = (40, 30, 230); return col
def render(pose, trav, elev, info, trail=None, path=None):
    img = np.full((H, W, 3), (48, 48, 48), np.uint8)
    t, res, cx, cy, Lx, Ly = info; n = trav.shape[0]
    xs = cx - Lx / 2 + (np.arange(n) + 0.5) * res; ys = cy - Ly / 2 + (np.arange(n) + 0.5) * res
    X, Y = np.meshgrid(xs, ys); ok = np.isfinite(elev) & np.isfinite(trav)
    cam = camera(pose)
    d = res / 2; corners = np.stack([np.stack([X - d, Y - d], -1), np.stack([X + d, Y - d], -1), np.stack([X + d, Y + d], -1), np.stack([X - d, Y + d], -1)], 2)
    P = np.concatenate([corners, np.repeat(elev[..., None, None], 4, 2)], -1)[ok]      # (k, 4, 3)
    uv, z = project(P, cam); col = cost_color(trav[ok].astype(float))
    shade = np.clip(0.75 + 0.25 * (elev[ok] - np.nanmin(elev)) / (np.nanmax(elev) - np.nanmin(elev) + 1e-6), 0.6, 1.0)
    order = np.argsort(-z.mean(1))
    for i in order:
        if (z[i] < 0.5).any(): continue
        cv2.fillConvexPoly(img, uv[i].astype(np.int32), tuple(int(v * shade[i]) for v in col[i]), cv2.LINE_AA)
    def poly3d(pts, color, w):
        uv2, z2 = project(np.asarray(pts, float), cam); k = z2 > 0.5
        if k.sum() > 1: cv2.polylines(img, [uv2[k].astype(np.int32)], False, color, w, cv2.LINE_AA)
    if trail is not None and len(trail) > 1: poly3d(trail, (255, 180, 60), 3)
    if path is not None and len(path) > 1: poly3d(path, (255, 255, 255), 2)
    # robot: 3 x 2.8 x 1.2 m box on the chassis pose
    Rb = Rq(*pose[3:7]); bx = np.array([[sx * 1.5, sy * 1.35, sz] for sz in (-0.45, 0.75) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])   # Perseverance body 3.0 x 2.7 m
    B = pose[:3] + bx @ Rb.T; uvb, zb = project(B, cam)
    if (zb > 0.5).all():
        for f in ((0, 1, 2, 3), (4, 5, 6, 7)): cv2.polylines(img, [uvb[list(f)].astype(np.int32)], True, (230, 230, 230), 2, cv2.LINE_AA)
        for a in range(4): cv2.line(img, tuple(uvb[a].astype(int)), tuple(uvb[a + 4].astype(int)), (230, 230, 230), 2, cv2.LINE_AA)
    return img


def render_mesh(pose, trav, elev, info, trail=None, path=None, light=(0.3, -0.4, 0.86)):
    """grid_map_rviz_plugin-like: one continuous triangle mesh through the cell centres (height = elevation),
    coloured by traversability, Lambert-shaded."""
    img = np.full((H, W, 3), (48, 48, 48), np.uint8)
    t, res, cx, cy, Lx, Ly = info; n = trav.shape[0]
    xs = cx - Lx / 2 + (np.arange(n) + 0.5) * res; ys = cy - Ly / 2 + (np.arange(n) + 0.5) * res
    X, Y = np.meshgrid(xs, ys); V = np.stack([X, Y, elev], -1); C = trav
    cam = camera(pose); L = np.asarray(light) / np.linalg.norm(light)
    tris, cols = [], []
    for (a, b, c) in (((0, 0), (0, 1), (1, 0)), ((0, 1), (1, 1), (1, 0))):
        A = V[a[0]:n - 1 + a[0], a[1]:n - 1 + a[1]]; Bv = V[b[0]:n - 1 + b[0], b[1]:n - 1 + b[1]]; Cv = V[c[0]:n - 1 + c[0], c[1]:n - 1 + c[1]]
        ca = C[a[0]:n - 1 + a[0], a[1]:n - 1 + a[1]]; cb = C[b[0]:n - 1 + b[0], b[1]:n - 1 + b[1]]; cc = C[c[0]:n - 1 + c[0], c[1]:n - 1 + c[1]]
        ok = np.isfinite(A[..., 2]) & np.isfinite(Bv[..., 2]) & np.isfinite(Cv[..., 2]) & np.isfinite(ca) & np.isfinite(cb) & np.isfinite(cc)
        tris.append(np.stack([A[ok], Bv[ok], Cv[ok]], 1)); cols.append((ca[ok] + cb[ok] + cc[ok]) / 3)
    T = np.concatenate(tris); cst = np.concatenate(cols)
    nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-9
    nrm *= np.sign(nrm[:, 2:3]) + (nrm[:, 2:3] == 0)
    shade = 0.45 + 0.55 * np.clip(nrm @ L, 0, 1)
    q = np.clip(cst / 0.8, 0, 1); base = np.stack([40 + 0 * q, 230 * np.clip(2 - 2 * q, 0, 1), 255 * np.clip(2 * q, 0, 1)], -1)
    col = (base * shade[:, None]).astype(np.uint8)
    uv, z = project(T, cam); keep = (z > 0.5).all(1)
    uv, z, col = uv[keep], z[keep], col[keep]
    for i in np.argsort(-z.mean(1)):
        cv2.fillConvexPoly(img, uv[i].astype(np.int32), tuple(int(v) for v in col[i]), cv2.LINE_AA)
    def poly3d(pts, color, w):
        uv2, z2 = project(np.asarray(pts, float), cam); k = z2 > 0.5
        if k.sum() > 1: cv2.polylines(img, [uv2[k].astype(np.int32)], False, color, w, cv2.LINE_AA)
    if trail is not None and len(trail) > 1: poly3d(trail, (255, 180, 60), 3)
    if path is not None and len(path) > 1: poly3d(path, (255, 255, 255), 2)
    Rb = Rq(*pose[3:7]); bx = np.array([[sx * 1.5, sy * 1.35, sz] for sz in (-0.45, 0.75) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])   # Perseverance body 3.0 x 2.7 m
    uvb, zb = project(pose[:3] + bx @ Rb.T, cam)
    if (zb > 0.5).all():
        for f in ((0, 1, 2, 3), (4, 5, 6, 7)): cv2.polylines(img, [uvb[list(f)].astype(np.int32)], True, (230, 230, 230), 2, cv2.LINE_AA)
        for a in range(4): cv2.line(img, tuple(uvb[a].astype(int)), tuple(uvb[a + 4].astype(int)), (230, 230, 230), 2, cv2.LINE_AA)
    return img


class WorldGrid:
    """Latest elevation / traversability per world cell from successive local travel maps (CUTE keeps a 20 m
    window; RViz with a fixed world frame shows what has been mapped so far)."""
    def __init__(self, lo=(-120.0, -160.0), size=(260.0, 260.0), res=0.2):
        self.lo = np.asarray(lo); self.res = res; n = (np.asarray(size) / res).astype(int)
        self.E = np.full((n[1], n[0]), np.nan, np.float32); self.T = np.full((n[1], n[0]), np.nan, np.float32)
    def add(self, trav, elev, info):
        t, res, cx, cy, Lx, Ly = info; n = trav.shape[0]
        xs = cx - Lx / 2 + (np.arange(n) + 0.5) * res; ys = cy - Ly / 2 + (np.arange(n) + 0.5) * res
        X, Y = np.meshgrid(xs, ys); ok = np.isfinite(elev) & np.isfinite(trav)
        ix = ((X - self.lo[0]) / self.res).astype(int); iy = ((Y - self.lo[1]) / self.res).astype(int)
        ok &= (ix >= 0) & (iy >= 0) & (ix < self.E.shape[1]) & (iy < self.E.shape[0])
        self.E[iy[ok], ix[ok]] = elev[ok]; self.T[iy[ok], ix[ok]] = trav[ok]
    def window(self, x, y, half):
        """(trav, elev, info) of the square window around (x, y), for render_mesh."""
        n = int(2 * half / self.res); i0 = int((y - half - self.lo[1]) / self.res); j0 = int((x - half - self.lo[0]) / self.res)
        i0 = np.clip(i0, 0, self.E.shape[0] - n); j0 = np.clip(j0, 0, self.E.shape[1] - n)
        cx = self.lo[0] + (j0 + n / 2) * self.res; cy = self.lo[1] + (i0 + n / 2) * self.res
        return self.T[i0:i0 + n, j0:j0 + n], self.E[i0:i0 + n, j0:j0 + n], (0, self.res, cx, cy, n * self.res, n * self.res)
