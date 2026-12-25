#!/usr/bin/env python3
"""Fall test of H1 walking policies on Main Crater in Isaac Sim: 32 robots at once, no sensors.
  marslab/isaac_python.sh .../finetune/eval_falls.py OUT.json STARTS.json TERRAIN.npz BATCHES NAME=POLICY.pt [NAME=POLICY.pt ...]
Per start (x, y, yaw, walk time, turn sign): stand 2 s, 0.3 m/s for 6-8 s, turn on the spot at 0.4 rad/s to 12 s after
the walk's start of the turn (10 s), stand 3 s, with the command handling of humanoid.py. Every policy gets the same starts.
A fall: tilt over 45 deg or pelvis under 0.5 m. Also measured: speed in the last 4 s of the walk, yaw rate in the last 7 s
of the turn, distance moved while turning. The ground heights for the policy come from TERRAIN.npz (terrain and rocks)."""
import json
import math
import os
import sys
import time

os.environ.setdefault('OMP_NUM_THREADS', '1')
HERE = os.path.dirname(os.path.realpath(__file__))
ENV = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'envs', 'isaac_sim', 'marslab'))
sys.path.insert(0, os.path.join(ENV, 'isaac'))
OUT, STARTS, TERRAIN, BATCHES = sys.argv[1:5]
POLICIES = [a.split('=', 1) for a in sys.argv[5:]]
sys.argv = sys.argv[:1]
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True})
import humanoid as H  # noqa: E402
import marslab.sim.spawn_clearance as clearance  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from marslab.runtime import assembly  # noqa: E402
from marslab.sim.physics_scene import normalize_reference_physics  # noqa: E402
from marslab.sim.point_instancer import normalize_external_prototypes  # noqa: E402
from marslab.sim.world_setup import create_world  # noqa: E402

N, GRAVITY = 32, 3.72
starts, g = json.load(open(STARTS)), np.load(TERRAIN)
Z, x0, y0, res = g['Z'], float(g['x0']), float(g['y0']), float(g['res'])


def ground(xy, _top=None):
    j, i = np.rint((xy[:, 0] - x0) / res).astype(int), np.rint((xy[:, 1] - y0) / res).astype(int)
    return Z[np.clip(i, 0, Z.shape[0] - 1), np.clip(j, 0, Z.shape[1] - 1)].astype(float)


world, stage = create_world(physics_dt=1 / 200, gravity=GRAVITY)
assembly._reference_user_usda(stage, os.path.join(ENV, 'thirdparty/MarsLab/assets/scene/main_crater/main_crater.usdz'))
scene = world.get_physics_context().prim_path
normalize_reference_physics(stage, '/World/Terrain', scene, GRAVITY)
normalize_external_prototypes(stage, '/World/Terrain')
clearance.resolve_spawn_clearance = lambda stage, terrain, robot, xyz, gap: xyz
with open(os.path.join(ENV, 'config/robots/h1.yaml')) as f:
    model = yaml.safe_load(f)['model']
nets, robots = {n: H.load_policy(p) for n, p in POLICIES}, []
for i in range(N):
    h = H.Humanoid({'namespace': f'r{i}', 'model': model, 'xy': starts[i][:2], 'yaw_deg': math.degrees(starts[i][2])}, POLICIES[0][1])
    h._spawn_lidar, h._after_physics, h.ground_below = (lambda *a: None), (lambda dt: None), ground
    h.spawn(stage, (0.0, 0.0), scene, GRAVITY)
    robots.append(h)
world.reset()
for h in robots:
    h.start(world)

result, wall = [], time.time()
for b in range(int(BATCHES)):
    for name, _ in POLICIES[b % 2:] + POLICIES[:b % 2]:          # order changes between batches
        for i, h in enumerate(robots):
            x, y, yaw, walk, sign = starts[b * N + i]
            f32 = lambda a: np.asarray(a, np.float32)
            h.view.set_world_poses(f32([[x, y, ground(np.array([[x, y]]))[0] + 1.05]]), f32([[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]]))
            h.view.set_joint_positions(f32(h.default[None]))
            h.view.set_joint_position_targets(f32(h.default[None]))
            h.view.set_joint_velocities(np.zeros((1, 19), np.float32))
            h.view.set_linear_velocities(np.zeros((1, 3), np.float32))
            h.view.set_angular_velocities(np.zeros((1, 3), np.float32))
            h.act, h.last_action, h.command, h.fallen, h.n = nets[name], np.zeros(19), H.Command(**model['command']), False, 0
            h.spec, h.fall, h.track = (walk, sign), None, []
        t0 = robots[0]._now()

        def phase(h):
            t, walk = h._now() - t0, h.spec[0]
            return ('stand', t) if t < 2 else ('walk', t - 2) if t < 2 + walk else ('turn', t - 2 - walk) if t < 12 + walk else ('end', t - 12 - walk)

        def cmd(h):
            p = phase(h)[0]
            return (0.3, 0.0) if p == 'walk' else (0.0, 0.4 * h.spec[1]) if p == 'turn' else (0.0, 0.0)
        for h in robots:
            h._cmd_vel = lambda h=h: cmd(h)
        k = 0
        while robots[0]._now() - t0 < 23.0:
            world.step(render=False)
            k += 1
            for h in robots:
                if h.fallen and h.fall is None:
                    h.fall = [phase(h)[0], round(phase(h)[1], 2)]
                if k % 20 == 0:
                    p, q = h.view.get_world_poses()
                    h.track.append((*phase(h), *H.flat(p)[:2], H.yaw_of(H.rotation(H.flat(q)))))
        for i, h in enumerate(robots):
            r = {'start': b * N + i, 'policy': name, 'fall': h.fall}
            if h.fall is None:
                w = np.array([a[1:] for a in h.track if a[0] == 'walk' and a[1] > h.spec[0] - 4])
                u = np.array([a[1:] for a in h.track if a[0] == 'turn' and a[1] > 3])
                yaw = np.unwrap(u[:, 3])
                r['speed'] = float(np.linalg.norm(w[-1, 1:3] - w[0, 1:3]) / (w[-1, 0] - w[0, 0]))
                r['yaw_rate'] = float((yaw[-1] - yaw[0]) / (u[-1, 0] - u[0, 0]) * h.spec[1])
                r['turn_drift'] = float(np.linalg.norm(u[-1, 1:3] - u[0, 1:3]))
            result.append(r)
        falls = [(r['start'], *r['fall']) for r in result[-N:] if r['fall']]
        print(f'BATCH {b} {name} falls {len(falls)} {falls} wall {time.time() - wall:.0f} s', flush=True)
        with open(OUT, 'w') as f:
            json.dump(result, f)
app.close()
