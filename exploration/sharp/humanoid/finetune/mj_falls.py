#!/usr/bin/env python3
"""The fall test of eval_falls.py in MuJoCo with MARE's settings: its h1.xml, 9.81 m/s^2, 2 ms Euler steps, its command
handling (MareHumanoids.cpp: ramps, heading and speed integrals) and its fall limits (tilt over 50 deg, pelvis under 0.6 m).
The ground is Main Crater without rocks (starts are 3 m from rocks), as a 0.1 m height field.
  python3 mj_falls.py starts SEED BATCHES TERRAIN.npz STARTS.json        starts for both tests, in batches of 32 at least 5 m apart
  python3 mj_falls.py run OUT.json STARTS.json TERRAIN.npz NAME=POLICY.pt [...]        (JOBS=20 processes)"""
import json
import math
import os
import re
import sys
from multiprocessing import Pool

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.realpath(__file__))
MARE = os.path.normpath(os.path.join(HERE, '../../../envs/unreal/mare/unreal/h1'))
GRID = np.stack(np.meshgrid(np.linspace(-0.8, 0.8, 17), np.linspace(-0.5, 0.5, 11), indexing='xy'), -1).reshape(-1, 2)
JOINTS = ('left_hip_yaw right_hip_yaw torso left_hip_roll right_hip_roll left_shoulder_pitch right_shoulder_pitch left_hip_pitch '
          'right_hip_pitch left_shoulder_roll right_shoulder_roll left_knee right_knee left_shoulder_yaw right_shoulder_yaw '
          'left_ankle right_ankle left_elbow right_elbow').split()
POSE = {'hip_pitch': -0.28, 'knee': 0.79, 'ankle': -0.52, 'shoulder_pitch': 0.28, 'elbow': 0.52}
Q0 = np.array([POSE.get(re.sub('^(left|right)_', '', n), 0.0) for n in JOINTS])


def clip(a, lo, hi):
    return min(max(a, lo), hi)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Ground:
    def __init__(self, path, step=5):
        d = np.load(path)
        self.T = d['T'][::step, ::step].astype(float)
        self.T -= self.T.min()
        self.x0, self.y0, self.r, self.rocks = float(d['x0']), float(d['y0']), float(d['res']) * step, d['rocks']

    def __call__(self, x, y):
        T = self.T
        u, v = np.clip((np.asarray(x) - self.x0) / self.r, 0, T.shape[1] - 1.001), np.clip((np.asarray(y) - self.y0) / self.r, 0, T.shape[0] - 1.001)
        i, j = v.astype(int), u.astype(int)
        a, c = v - i, u - j
        return (T[i, j] * (1 - c) + T[i, j + 1] * c) * (1 - a) + (T[i + 1, j] * (1 - c) + T[i + 1, j + 1] * c) * a


def starts(seed, batches, terrain):
    """x, y, yaw, walk time, turn sign: slope up to 10 deg, 3 m from rocks, start and end of the walk 2.5 m inside the height
    field (a robot that steps over its edge falls whatever the policy)."""
    g, rng, pool, out = Ground(terrain), np.random.default_rng(seed), [], []
    while len(pool) < 1200 * batches:
        x, y = rng.uniform(-2, 38), rng.uniform(-18, 14)
        slope = math.hypot(g(x + .8, y) - g(x - .8, y), g(x, y + .8) - g(x, y - .8)) / 1.6
        if slope < math.tan(math.radians(10)) and min(math.hypot(max(b[0] - x, 0, x - b[3]), max(b[1] - y, 0, y - b[4])) for b in g.rocks) >= 3:
            s = (x, y, rng.uniform(-math.pi, math.pi), rng.uniform(6, 8), float(rng.choice([-1, 1])))
            u, v = np.array([x, x + 0.3 * s[3] * math.cos(s[2])]) - g.x0, np.array([y, y + 0.3 * s[3] * math.sin(s[2])]) - g.y0
            if min(u.min(), v.min(), (g.T.shape[1] - 1) * g.r - u.max(), (g.T.shape[0] - 1) * g.r - v.max()) >= 2.5:
                pool.append(s)
    for _ in range(batches):
        for _ in range(200):            # first fit; another order when it leaves no room for 32
            batch, rest = [], []
            for s in pool:
                (batch if len(batch) < 32 and all(math.hypot(s[0] - q[0], s[1] - q[1]) >= 5 for q in batch) else rest).append(s)
            if len(batch) == 32:
                break
            rng.shuffle(pool)
        else:
            raise SystemExit('not enough room for 32 starts 5 m apart')
        pool, out = rest, out + batch
    return out


def model(g):
    import mujoco
    xml = open(os.path.join(MARE, 'h1.xml')).read()
    s = mujoco.MjSpec.from_string(re.sub(r'<geom class="visual"[^>]*/>|<mesh [^>]*/>', '', xml))
    s.option.timestep, s.option.integrator, s.option.gravity = 0.002, mujoco.mjtIntegrator.mjINT_EULER, [0, 0, -9.81]
    ny, nx = g.T.shape
    hx, hy = (nx - 1) * g.r / 2, (ny - 1) * g.r / 2
    f = s.add_hfield(name='ground', nrow=ny, ncol=nx, size=[hx, hy, float(g.T.max()), 0.5])
    f.userdata = (g.T / g.T.max()).flatten().tolist()
    s.worldbody.add_geom(name='ground', type=mujoco.mjtGeom.mjGEOM_HFIELD, hfieldname='ground', pos=[g.x0 + hx, g.y0 + hy, 0])
    return s.compile()


def policy(path):
    sys.path.insert(0, os.path.join(HERE, '..'))
    from export_policy import load
    sd = load(path)['model_state_dict']
    layers = [(sd[f'actor.{k}.weight'].astype(float), sd[f'actor.{k}.bias'].astype(float)) for k in (0, 2, 4, 6)]

    def act(x):
        for i, (w, b) in enumerate(layers):
            x = w @ x + b
            if i < 3:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        return x
    return act


W = {}


def setup(terrain, policies):
    W['g'] = Ground(terrain)
    W['m'] = model(W['g'])
    W['act'] = {n: policy(p) for n, p in policies}


def trial(job):
    import mujoco
    k, (x, y, yaw, walk, sign), name = job
    m, g, act = W['m'], W['g'], W['act'][name]
    d, find = mujoco.MjData(m), lambda t, n: mujoco.mj_name2id(m, t, n)
    joints = [find(mujoco.mjtObj.mjOBJ_JOINT, n) for n in JOINTS]
    qa, va = m.jnt_qposadr[joints], m.jnt_dofadr[joints]
    motors = [find(mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in JOINTS]
    if min(joints + motors) < 0:
        raise RuntimeError('joint or actuator names of h1.xml changed')
    torso, pelvis = find(mujoco.mjtObj.mjOBJ_BODY, 'torso_link'), find(mujoco.mjtObj.mjOBJ_BODY, 'pelvis')
    d.qpos[:3], d.qpos[3:7], d.qpos[qa] = [x, y, g(x, y) + 1.06], [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], Q0
    mujoco.mj_forward(m, d)
    last, v, w, bias, head, track, dt = np.zeros(19), 0.0, 0.0, 0.1, yaw, [], 0.02
    for i in range(int((15 + walk) / dt)):
        t = i * dt
        ph, tp = ('stand', t) if t < 2 else ('walk', t - 2) if t < 2 + walk else ('turn', t - 2 - walk) if t < 12 + walk else ('end', t - 12 - walk)
        mujoco.mj_kinematics(m, d)
        R = d.xmat[pelvis].reshape(3, 3)
        now, vb = math.atan2(R[1, 0], R[0, 0]), R.T @ d.qvel[:3]
        if R[2, 2] < math.cos(math.radians(50)) or d.qpos[2] - g(d.qpos[0], d.qpos[1]) < 0.6:
            return {'start': k, 'policy': name, 'gravity': 9.81, 'fall': [ph, round(tp, 2)]}
        v += clip((0.3 if ph == 'walk' else 0.0) - v, -0.3 * dt, 0.3 * dt)
        w += clip((0.4 * sign if ph == 'turn' else 0.0) - w, -0.5 * dt, 0.5 * dt)
        err = clip(wrap(head + w * dt - now), -1, 1)
        head = now + err
        bias = clip(bias + 0.3 * (v - vb[0]) * dt, -0.2, 0.3)
        p, r = d.xpos[torso], d.xmat[torso]
        c, s = math.cos(math.atan2(r[3], r[0])), math.sin(math.atan2(r[3], r[0]))
        scan = p[2] - g(p[0] + c * GRID[:, 0] - s * GRID[:, 1], p[1] + s * GRID[:, 0] + c * GRID[:, 1]) - 0.5
        last = act(np.concatenate([vb, d.qvel[3:6], -R[2], [clip(v + bias, -0.3, 1), 0, clip(w + 1.5 * err, -1, 1)],
                                   d.qpos[qa] - Q0, d.qvel[va], last, np.clip(scan, -1, 1)]))
        d.ctrl[motors] = Q0 + 0.5 * last
        mujoco.mj_step(m, d, nstep=10)
        if i % 5 == 0:
            track.append((ph, tp, d.qpos[0], d.qpos[1], now))
    a = np.array([q[1:] for q in track if q[0] == 'walk' and q[1] > walk - 4])
    b = np.array([q[1:] for q in track if q[0] == 'turn' and q[1] > 3])
    yaws = np.unwrap(b[:, 3])
    return {'start': k, 'policy': name, 'gravity': 9.81, 'fall': None,
            'speed': float(np.linalg.norm(a[-1, 1:3] - a[0, 1:3]) / (a[-1, 0] - a[0, 0])),
            'yaw_rate': float((yaws[-1] - yaws[0]) / (b[-1, 0] - b[0, 0]) * sign),
            'turn_drift': float(np.linalg.norm(b[-1, 1:3] - b[0, 1:3]))}


if __name__ == '__main__':
    if sys.argv[1] == 'starts':
        S = starts(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
        with open(sys.argv[5], 'w') as f:
            json.dump(S, f)
    else:
        out, S, terrain = sys.argv[2], json.load(open(sys.argv[3])), sys.argv[4]
        P = [a.split('=', 1) for a in sys.argv[5:]]
        with Pool(int(os.environ.get('JOBS', 4)), setup, (terrain, P)) as pool:
            R = pool.map(trial, [(k, s, n) for k, s in enumerate(S) for n, _ in P], chunksize=4)
        with open(out, 'w') as f:
            json.dump(R, f)
        for n, _ in P:
            print(n, 'falls', sum(r['policy'] == n and bool(r['fall']) for r in R), 'of', len(S))
