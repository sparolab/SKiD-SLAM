#!/usr/bin/env python3
"""Standing test in MuJoCo (MARE's h1.xml, 2 ms Euler, Main Crater without rocks): stand 2 s, walk 4 s at 0.3 m/s, then a zero command for
60 s, with a command handling and gravity per case:
  mare981  MARE's handling (MareHumanoids.cpp), 9.81; mare_v0: its speed offset and integral fixed at 0; mare_h0: heading hold off
  ours372  humanoid.py's, 3.72       raw981, raw372  the command goes straight to the policy
Starts in four groups by the slope under the standing robot: side 0-3, 3-6, 6-9 deg (up/down below 3), up or down 6-9 deg (side below 3).
  python3 mj_stand.py starts SEED N TERRAIN.npz STARTS.json
  python3 mj_stand.py run OUT.json STARTS.json TERRAIN.npz NAME=POLICY.pt [...]     (JOBS processes; CASES=a,b)
  python3 mj_stand.py show OUT.json
A fall: tilt over 50 deg or pelvis under 0.6 m. It begins when the tilt last leaves 15 deg."""
import json
import math
import os
import subprocess
import sys
import time
from multiprocessing import Pool

import numpy as np
from mj_falls import GRID, JOINTS, Q0, W, clip, setup, wrap

GRAVITY = {'mare981': 9.81, 'mare_v0': 9.81, 'mare_h0': 9.81, 'ours372': 3.72, 'raw981': 9.81, 'raw372': 3.72}
TIMES = (5, 10, 20, 40, 60)


class Ours:
    """humanoid.py, Command; integrator limits 0 .. 0.5 m/s, heading error 0.4 rad."""

    def __init__(self, yaw):
        self.trim, self.speed, self.head, self.sat = 0.0, 0.0, yaw, (False, False)

    def step(self, v, w, speed, yaw, dt):
        self.speed += (speed - self.speed) * dt
        self.trim = clip(self.trim + 0.4 * (v - self.speed) * dt, 0.0, 0.5)
        self.head = wrap(self.head + w * dt)
        err = wrap(self.head - yaw)
        self.sat = (self.trim >= 0.499, abs(err) >= 0.4)
        if abs(err) > 0.4:
            err = math.copysign(0.4, err)
            self.head = wrap(yaw + err)
        self.err = err
        if v <= 0.02 and abs(w) < 0.02 and abs(err) < 0.1 and self.trim < 0.05:
            return 0.0, 0.0
        return v + self.trim, clip(w + err, -1, 1)


class Mare:
    """MareHumanoids.cpp; integrator limits -0.2 .. 0.3 m/s, heading error 1 rad."""

    speed_hold, heading_hold = True, True

    def __init__(self, yaw):
        self.v, self.w, self.head, self.sat = 0.0, 0.0, yaw, (False, False)
        self.trim = 0.1 if self.speed_hold else 0.0

    def step(self, v, w, speed, yaw, dt):
        self.v += clip(v - self.v, -0.3 * dt, 0.3 * dt)
        self.w += clip(w - self.w, -0.5 * dt, 0.5 * dt)
        self.err = clip(wrap(self.head + self.w * dt - yaw), -1, 1) if self.heading_hold else 0.0
        self.head = yaw + self.err
        if self.speed_hold:
            self.trim = clip(self.trim + 0.3 * (self.v - speed) * dt, -0.2, 0.3)
        self.sat = (self.trim >= 0.299 or self.trim <= -0.199, abs(self.err) >= 0.999)
        return clip(self.v + self.trim, -0.3, 1), clip(self.w + 1.5 * self.err, -1, 1)


class MareV0(Mare):
    speed_hold = False


class MareH0(Mare):
    heading_hold = False


class Raw:
    trim, err, sat = 0.0, 0.0, (False, False)

    def __init__(self, yaw):
        pass

    def step(self, v, w, speed, yaw, dt):
        return v, w


HANDLING = {'mare981': Mare, 'mare_v0': MareV0, 'mare_h0': MareH0, 'ours372': Ours, 'raw981': Raw, 'raw372': Raw}


GROUPS = ('side 0-3', 'side 3-6', 'side 6-9', 'up/down 6-9')


def starts(seed, n, terrain):
    """x, y, yaw, group: n / 4 per group, in turns; 3 m from rocks, 2.5 m inside the height field with the walk."""
    from mj_falls import Ground
    g, rng, out = Ground(terrain), np.random.default_rng(seed), [[] for _ in GROUPS]
    while min(map(len, out)) < n // 4:
        x, y, a = rng.uniform(-1.5, 37.5), rng.uniform(-17.5, 13.5), rng.uniform(-math.pi, math.pi)
        c, s = math.cos(a), math.sin(a)
        u, v = x + 1.2 * c, y + 1.2 * s
        if min(x - g.x0, u - g.x0, y - g.y0, v - g.y0, 40 - x, 40 - u, 16 - y, 16 - v) < 2.5:
            continue
        up = abs(math.degrees(math.atan((g(u + .8 * c, v + .8 * s) - g(u - .8 * c, v - .8 * s)) / 1.6)))
        side = abs(math.degrees(math.atan((g(u - .8 * s, v + .8 * c) - g(u + .8 * s, v - .8 * c)) / 1.6)))
        k = int(side // 3) if up < 3 and side < 9 else 3 if side < 3 and 6 <= up < 9 else None
        if k is None or len(out[k]) >= n // 4:
            continue
        if min(math.hypot(max(b[0] - u, 0, u - b[3]), max(b[1] - v, 0, v - b[4])) for b in g.rocks) >= 3:
            out[k].append((x, y, a, k))
    return [s for four in zip(*out) for s in four]


def trial(job):
    import mujoco
    k, (x, y, yaw, group), name, case = job
    while subprocess.run(['pgrep', '-f', '^python3 isaac/finetune/mj_falls.py run'], stdout=subprocess.DEVNULL).returncode == 0:
        time.sleep(10)                       # a scored MuJoCo part runs: wait
    m, g, act = W['m'], W['g'], W['act'][name]
    m.opt.gravity[2] = -GRAVITY[case]
    d, find = mujoco.MjData(m), lambda t, n: mujoco.mj_name2id(m, t, n)
    joints = [find(mujoco.mjtObj.mjOBJ_JOINT, n) for n in JOINTS]
    qa, va = m.jnt_qposadr[joints], m.jnt_dofadr[joints]
    motors = [find(mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in JOINTS]
    body = lambda n: find(mujoco.mjtObj.mjOBJ_BODY, n)
    torso, pelvis, feet = body('torso_link'), body('pelvis'), [body('left_ankle_link'), body('right_ankle_link')]
    d.qpos[:3], d.qpos[3:7], d.qpos[qa] = [x, y, g(x, y) + 1.06], [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], Q0
    mujoco.mj_forward(m, d)
    h, last, dt, log, fall = HANDLING[case](yaw), np.zeros(19), 0.02, [], None
    ground, air, steps = m.geom('ground').id, [0, 0], []        # steps: times at which a foot left the ground for 0.06 s
    for i in range(int(66 / dt)):
        t = i * dt - 6.0                     # 0 = the zero command after the walk
        mujoco.mj_kinematics(m, d)
        R = d.xmat[pelvis].reshape(3, 3)
        now, vb = math.atan2(R[1, 0], R[0, 0]), R.T @ d.qvel[:3]
        tilt = math.degrees(math.acos(clip(R[2, 2], -1, 1)))
        if tilt > 50 or d.qpos[2] - g(d.qpos[0], d.qpos[1]) < 0.6:
            fall = round(t, 2)
            break
        speed = vb[0] if case.startswith('mare') else d.qvel[0] * math.cos(now) + d.qvel[1] * math.sin(now)
        vx, wz = h.step(0.3 if -4 <= t < 0 else 0.0, 0.0, speed, now, dt)
        touch = {int(m.geom_bodyid[b if a == ground else a]) for a, b in d.contact.geom[:d.ncon] if ground in (a, b)}
        for j, b in enumerate(feet):
            air[j] = 0 if b in touch else air[j] + 1
            if air[j] == 3 and t >= 0:
                steps.append(t)
        if i % 5 == 0 and t >= 0:
            f = d.xpos[feet][:, :2].mean(0)
            q = d.qpos[:2]
            dz = np.array([g(q[0] + .4, q[1]) - g(q[0] - .4, q[1]), g(q[0], q[1] + .4) - g(q[0], q[1] - .4)]) / 0.8
            down = -dz / max(np.linalg.norm(dz), 1e-6)                   # downhill
            log.append((t, tilt, f[0], f[1], now, h.trim, h.err, *h.sat, vx, wz, math.degrees(math.asin(clip(R[0, 2] * down[0] + R[1, 2] * down[1], -1, 1)))))
        p, r = d.xpos[torso], d.xmat[torso]
        c, s = math.cos(math.atan2(r[3], r[0])), math.sin(math.atan2(r[3], r[0]))
        scan = p[2] - g(p[0] + c * GRID[:, 0] - s * GRID[:, 1], p[1] + s * GRID[:, 0] + c * GRID[:, 1]) - 0.5
        last = act(np.concatenate([vb, d.qvel[3:6], -R[2], [vx, 0, wz], d.qpos[qa] - Q0, d.qvel[va], last, np.clip(scan, -1, 1)]))
        d.ctrl[motors] = Q0 + 0.5 * last
        mujoco.mj_step(m, d, nstep=10)
    r = {'start': k, 'policy': name, 'case': case, 'group': GROUPS[group], 'fall': fall}
    if log:
        L = np.array(log, float)
        at = lambda t: L[np.abs(L[:, 0] - t).argmin()]
        end = fall if fall is not None else 60
        r['tilt'] = {str(t): float(at(t)[1]) for t in TIMES if t <= end}
        r['downhill'] = {str(t): float(at(t)[11]) for t in TIMES if t <= end}
        r['steps'] = [int(sum(10 * j <= q < 10 * j + 10 for q in steps)) for j in range(6) if 10 * j + 10 <= end]
        r['speed_int'] = [float(at(5)[5]), float(L[-1, 5])]
        if end > 6:
            r['feet_drift'] = float(np.hypot(*(L[-1, 2:4] - at(5)[2:4])))
            r['turned'] = float(math.degrees(np.unwrap(L[:, 4])[-1] - np.unwrap(L[:, 4])[np.abs(L[:, 0] - 5).argmin()]))
        r['cmd_end'] = [float(v) for v in L[-50:, 9:11].mean(0)]
        if fall is not None:
            low = np.flatnonzero(L[:, 1] < 15)
            b = L[low[-1] if len(low) else 0]
            r['begin'] = {'t': float(b[0]), 'trim': float(b[5]), 'heading_error': float(b[6]), 'speed_saturated': bool(b[7]), 'heading_saturated': bool(b[8]), 'downhill': float(b[11]), 'steps_10s_before': int(sum(b[0] - 10 <= q < b[0] for q in steps)), 'cmd': [float(b[9]), float(b[10])]}
    return r


def show(R):
    from compare_falls import interval
    key = lambda r: (r['case'], r['policy'])
    q = lambda v, a: float(np.percentile(v, a)) if len(v) else float('nan')
    line = lambda S, f, T: ', '.join(f'{t} s {q(v, 50):.1f}/{q(v, 95):.1f}' for t in T if (v := [r[f][str(t)] for r in S if str(t) in r.get(f, {})]))
    for c, p in sorted(dict.fromkeys(map(key, R)), key=lambda k: (list(GRAVITY).index(k[0]), k[1] != 'old')):
        S = [r for r in R if key(r) == (c, p)]
        F = [r for r in S if r['fall'] is not None]
        U = [r for r in S if r['fall'] is None]
        lo, hi = interval(len(F), len(S))
        print(f'== {c} {p}: {len(F)} falls of {len(S)} = {100 * len(F) / len(S):.1f} % (95 % {100 * lo:.1f}-{100 * hi:.1f}); by group ' + ', '.join(f'{k} {sum(r["fall"] is not None for r in S if r["group"] == k)}/{sum(r["group"] == k for r in S)}' for k in GROUPS))
        if F:
            B = [r['begin'] for r in F if 'begin' in r]
            print(f'   falls at {sorted(round(r["fall"], 1) for r in F)[:30]} s; when they began: speed integrator at its limit {sum(b["speed_saturated"] for b in B)} of {len(B)}, heading {sum(b["heading_saturated"] for b in B)}, '
                  f'lean downhill median {q([b["downhill"] for b in B], 50):.1f} deg, foot lifts in the 10 s before median {q([b["steps_10s_before"] for b in B], 50):.0f}')
        print(f'   lean [deg] median/95 %: {line(S, "tilt", TIMES)}; of it downhill: {line(S, "downhill", TIMES)}')
        g = [r['tilt']['60'] - r['tilt']['5'] for r in U if '60' in r['tilt']]
        d, a, st = [r['feet_drift'] for r in U if 'feet_drift' in r], [abs(r['turned']) for r in U if 'turned' in r], [r['steps'] for r in U if len(r.get('steps', [])) == 6]
        print(f'   up for 60 s: lean grew > 3 deg from 5 to 60 s in {sum(v > 3 for v in g)} of {len(g)}; feet moved 5-60 s median {q(d, 50):.2f}, 95 % {q(d, 95):.2f} m; turned median {q(a, 50):.0f}, 95 % {q(a, 95):.0f} deg; '
              f'foot lifts per 10 s, median {[q([v[j] for v in st], 50) for j in range(6)]}; without any lift from 10 s on {sum(sum(v[1:]) == 0 for v in st)} of {len(st)}')


if __name__ == '__main__':
    if sys.argv[1] == 'starts':
        S = starts(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
        with open(sys.argv[5], 'w') as f:
            json.dump(S, f)
    elif sys.argv[1] == 'show':
        show(json.load(open(sys.argv[2])))
    else:
        out, S, terrain = sys.argv[2], json.load(open(sys.argv[3])), sys.argv[4]
        P = [a.split('=', 1) for a in sys.argv[5:]]
        cases = os.environ.get('CASES', ','.join(GRAVITY)).split(',')
        R = []
        with Pool(int(os.environ.get('JOBS', 2)), setup, (terrain, P)) as pool:
            for r in pool.imap(trial, [(k, s, n, c) for k, s in enumerate(S) for c in cases for n, _ in P]):
                R.append(r)
                if len(R) % 100 == 0:
                    with open(out, 'w') as f:
                        json.dump(R, f)
        with open(out, 'w') as f:
            json.dump(R, f)
        show(R)
