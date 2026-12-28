"""gap_test_offline.py: D4 -- HerculesBodies.h gap against MuJoCo mj_geomDistance on random boxes and cylinders, plus robot-sized near contacts."""
import subprocess, sys, json, numpy as np, mujoco
subprocess.check_call(['clang++-12', '-O2', '-std=c++14', '-I/work/HERCULES/Unreal/Plugins/AirSim/Source/Hercules', '/work/checks/bodies_offline.cpp', '-o', '/tmp/bodies_offline'])
m = mujoco.MjModel.from_xml_string('<mujoco><option><flag nativeccd="enable"/></option><worldbody>' + ''.join('<body name="%s%d" mocap="true"><geom name="%s%d" type="%s" size="1 1 1"/></body>' % (n, i, n, i, t) for i in (0, 1) for n, t in (('b', 'box'), ('c', 'cylinder'))) + '</worldbody></mujoco>'); d = mujoco.MjData(m); m.opt.ccd_tolerance = 1e-9; m.opt.ccd_iterations = 500
r = np.random.default_rng(3); L = []; ref = []; N = 20000
for k in range(N):
    p = []; g = []
    for i in (0, 1):
        c = r.random() < .5; h = r.uniform(.05, .6, 3); h[1] = h[0] if c else h[1]; q = r.normal(size=4); q = q / np.linalg.norm(q) if r.random() < .5 else np.array([np.cos(a := r.uniform(-np.pi, np.pi)), 0, 0, np.sin(a)]); x = r.uniform(-1, 1, 3) * (1.2 if k % 2 else .7); p += [float(c), *h, *x, *q]
        n = ('c' if c else 'b') + str(i); gi = m.geom(n).id; m.geom_size[gi] = [h[0], h[2], 0] if c else h; b = m.body(n).mocapid[0]; d.mocap_pos[b] = x; d.mocap_quat[b] = q; g.append(gi); m.geom_rbound[gi] = np.linalg.norm(h) * 1.5
    mujoco.mj_kinematics(m, d); ref.append(mujoco.mj_geomDistance(m, d, g[0], g[1], 5.0, None)); L.append(' '.join('%.17g' % x for x in p))
o = np.array(list(map(float, subprocess.run(['/tmp/bodies_offline'], input='\n'.join(L), text=True, capture_output=True).stdout.split()))); ref = np.array(ref); s = ref > 1e-4; e = np.abs(o - ref)[s]; inside = ref < -1e-4
# Pairs where the two disagree: decided by a third method, alternating projections (points of both bodies: upper bound) and the separating plane between them (lower bound)
def R(q): w, x, y, z = q; return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
def proj(b, p):
    M = R(b[7:]); l = M.T @ (p - b[4:7])
    if b[0]: n = np.hypot(l[0], l[1]); l[:2] *= min(1, b[1] / max(n, 1e-300))
    else: l[:2] = np.clip(l[:2], -b[1:3], b[1:3])
    l[2] = np.clip(l[2], -b[3], b[3]); return b[4:7] + M @ l
def sup(b, u):
    l = R(b[7:]).T @ u; h = b[1] * np.hypot(l[0], l[1]) if b[0] else abs(l[0]) * b[1] + abs(l[1]) * b[2]; return b[4:7] @ u + h + abs(l[2]) * b[3]
dis = np.nonzero(s & (np.abs(o - ref) > 1e-5))[0]; w_me = w_mj = 0; unc = 0
for i in dis:
    v = np.array(list(map(float, L[i].split()))); A, B = v[:11], v[11:]; p = A[4:7]
    for _ in range(20000):
        q = proj(B, p); p2 = proj(A, q)
        if np.linalg.norm(p2 - p) < 1e-13: break
        p = p2
    up = np.linalg.norm(p - q); u = (q - p) / up; lo = -(sup(B, -u)) - sup(A, u); unc += up - lo > 1e-5; w_me = max(w_me, abs(o[i] - up)); w_mj = max(w_mj, abs(ref[i] - up))
    if abs(o[i] - ref[i]) > 1e-3: print('  pair %d: this code %.6f, MuJoCo %.6f, third method between %.6f and %.6f' % (i, o[i], ref[i], lo, up))
print('%d pairs differ from MuJoCo by > 0.01 mm. Third method (bounds agree for all but %d): largest error of this code %.1e m, of MuJoCo %.1e m' % (len(dis), unc, w_me, w_mj))
ok = not (o[inside] > 1e-6).sum(); print('%s D4 as written (against MuJoCo, 0.1 mm)' % ('PASS' if ok and e.max() <= 1e-4 else 'FAIL'), '| %s with the disputed pairs decided by the third method' % ('PASS' if ok and w_me <= 1e-4 and unc == 0 else 'FAIL'))
json.dump(dict(max_vs_mujoco=float(e.max()), disputed=len(dis), max_error_this_code=float(w_me), max_error_mujoco=float(w_mj)), open('/work/tools/gap_offline.json', 'w'))
