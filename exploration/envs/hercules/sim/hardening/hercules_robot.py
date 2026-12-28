#!/usr/bin/env python3
"""hercules_robot.py --robot go2|husky --config hub.json --log out.npz

MuJoCo side of the lockstep hub (HerculesHub in Unreal). 1 ms physics, 20 ms control, one state every 5 ms.
Protocol (TCP 127.0.0.1:bridge_port, little-endian): HELLO, then for each request (20 ms command) a batch of 4 states.
Unreal asks one batch ahead, so a command acts 15-35 ms (lockstep time) after setCommand.
IMU at the site 'imu', mean over the five 1 ms physics steps that end at the stamp. gyro = MuJoCo gyro sensor. Specific force = the velocity change
the integrator really gave the IMU site, minus gravity. MuJoCo's own accelerometer sensor uses qacc from before the implicit damping step, which is not
the acceleration that moves the robot (2 s velocity error 0.16 m/s on the Husky, 0.01 on the Go2; the applied one 0.0005 and 0.004).
"imu_source": "sensor" in hub.json publishes the raw accelerometer instead."""
import argparse, json, math, os, signal, socket, struct, sys, time
for k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'GO2_TORCH_THREADS'): os.environ.setdefault(k, '1')
import numpy as np, mujoco
import mj_world
HELLO, REQUEST, STATES = 0x48554231, 0x48554232, 0x48554233
SUB, PER_BATCH, DT = 5, 4, 0.001        # physics steps per 5 ms state, states per control step

class Robot:
    def __init__(s, name, m, start, ground=0.0):
        s.model, s.data = mj_world.build(name, m, DT)
        s.base = mujoco.mj_name2id(s.model, mujoco.mjtObj.mjOBJ_BODY, 'base')
        s.acc_adr = s.model.sensor('imu_acc').adr[0]; s.gyro_adr = s.model.sensor('imu_gyro').adr[0]
        s.nj = s.model.nq - 7; s.site = s.model.site('imu').pos.copy(); s.raw = False; s.g = s.model.opt.gravity.copy(); s.falls = 0; s.fallen = False; s.tilt_steps = 0; s.recover = False
        s.start = start; s.place(start[0], start[1], start[2], math.radians(start[3]))
    def place(s, x, y, z, yaw):
        d = s.data; mujoco.mj_resetData(s.model, d)
        d.qpos[0:3] = (x, y, z); d.qpos[3:7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)); s.init_joints(); mujoco.mj_forward(s.model, d)
    def init_joints(s): pass
    def yaw(s): w, x, y, z = s.data.qpos[3:7]; return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    def up_z(s): w, x, y, z = s.data.qpos[3:7]; return 1 - 2 * (x * x + y * y)
    def gravity_body(s): R = s.rot(); return R.T @ np.array([0, 0, -1.0])
    def rot(s): R = np.zeros(9); mujoco.mju_quat2Mat(R, s.data.qpos[3:7]); return R.reshape(3, 3)
    def control(s, cmd): raise NotImplementedError      # once per 20 ms
    def site_vel(s): return s.data.qvel[0:3] + s.rot() @ np.cross(s.data.qvel[3:6], s.site)
    def torque(s): pass                                  # once per 1 ms
    standing = True
    def batch(s, cmd):
        """Advance 20 ms; returns 4 rows of 31 doubles: pos3 quat4 v_world3 w_body3 gyro3 acc3 joints12."""
        d, m = s.data, s.model; out = np.zeros((PER_BATCH, 31)); s.control(cmd); v0 = s.site_vel(); q0 = d.qpos[3:7].copy()
        for i in range(PER_BATCH):
            g = np.zeros(3); a = np.zeros(3)
            for _ in range(SUB):
                s.torque(); mujoco.mj_step(m, d)
                a += d.sensordata[s.acc_adr:s.acc_adr + 3]      # of the step just taken (its force over 1 ms)
                g += d.qvel[3:6]                                 # = gyro sensor of the new state (site axes = body axes)
            if s.raw: a /= SUB
            else:
                v1 = s.site_vel(); q1 = d.qpos[3:7].copy(); q = q0 + q1; R = np.zeros(9); mujoco.mju_quat2Mat(R, q / np.linalg.norm(q))
                a = R.reshape(3, 3).T @ ((v1 - v0) / (SUB * DT) - s.g); v0, q0 = v1, q1
            r = out[i]; r[0:7] = d.qpos[0:7]; r[7:10] = d.qvel[0:3]; r[10:13] = d.qvel[3:6]; r[13:16] = g / SUB; r[16:19] = a
            r[19:19 + min(12, s.nj)] = d.qpos[7:7 + min(12, s.nj)]
        s.tilt_steps = s.tilt_steps + 1 if s.up_z() < 0.5 else 0
        if s.tilt_steps == 25:
            s.falls += 1; s.fallen = True; print('FALLEN at mj_time %.3f, pose %s' % (d.time, np.round(d.qpos[:7], 3)), flush=True)
            if s.recover: x, y, z = d.qpos[0:3]; s.place(x, y, z + 0.3, s.yaw()); s.fallen = False
        elif s.fallen and s.up_z() > 0.8: s.fallen = False
        return out

RW, SEP = 0.1651, 0.555 * float(os.environ.get('HUSKY_SEP', '2.25'))   # wheel radius; effective track, calibrated here for yaw-rate tracking (Clearpath: 1.875)
class Husky(Robot):
    def __init__(s, *a): s.v = s.w = 0.0; super().__init__('husky', *a)
    def control(s, cmd):          # Clearpath husky_control limits: 1 m/s, 2 rad/s, 3 m/s2, 6 rad/s2; open loop
        v, w = float(np.clip(cmd[0], -1, 1)), float(np.clip(cmd[2], -2, 2))
        s.v += float(np.clip(v - s.v, -0.06, 0.06)); s.w += float(np.clip(w - s.w, -0.12, 0.12))
        l, r = (s.v - s.w * SEP / 2) / RW, (s.v + s.w * SEP / 2) / RW; s.data.ctrl[:] = (l, r, l, r); s.standing = s.v == 0 and s.w == 0

class Go2(Robot):
    """robot_lab policy for motion, joint PD stand at zero command. Hysteresis: the policy starts when |v| > V_ON or |yaw rate| > W_ON;
    after the command has been below V_OFF/W_OFF for T_OFF s the legs are blended to the stand pose and held."""
    V_ON, W_ON, V_OFF, W_OFF, T_OFF, BLEND = 0.05, 0.10, 0.02, 0.04, 0.30, 0.50
    KP, KD, LIM = 60.0, 5.0, 33.5
    YAW_KI, YAW_MAX = float(os.environ.get('GO2_YAW_KI', '1.0')), 0.5   # slow gyro loop: the policy alone turns ~0.13 rad/s while walking straight
    def __init__(s, *a):
        sys.path.insert(0, os.environ.get('HERCULES_GO2', '/work/HERCULES/PythonClient/go2'))
        import go2_mujoco_bridge as gmb
        s.policy = gmb.LocoPolicy(os.environ.get('GO2_POLICY_DIR', '/work/go2/policies'), 'robot_lab')
        s.stand = s.policy.stand_pose; s.mode = 'stand'; s.q_from = s.stand.copy(); s.t_mode = -10.0; s.low_since = 0.0; s.target = s.stand.copy(); s.wi = 0.0
        super().__init__('go2', *a)
    def init_joints(s): s.data.qpos[7:19] = s.stand; s.policy.reset(); s.mode = 'stand'; s.q_from = s.stand.copy(); s.t_mode = -10.0
    def control(s, cmd):
        d = s.data; t = d.time; v = math.hypot(cmd[0], cmd[1]); w = abs(cmd[2])
        if s.mode == 'stand' and (v > s.V_ON or w > s.W_ON): s.mode = 'walk'; s.policy.reset(); s.low_since = t; s.wi = 0.0
        if s.mode == 'walk':
            if v > s.V_OFF or w > s.W_OFF: s.low_since = t
            elif t - s.low_since >= s.T_OFF: s.mode = 'stand'; s.q_from = d.qpos[7:19].copy(); s.t_mode = t
        if s.mode == 'walk':
            c = np.array(cmd, float) if (v > s.V_OFF or w > s.W_OFF) else np.zeros(3)
            s.wi = float(np.clip(s.wi + s.YAW_KI * 0.02 * (c[2] - d.qvel[5]), -s.YAW_MAX, s.YAW_MAX)); c[2] += s.wi
            s.target = s.policy.step(c, d.qvel[3:6].copy(), s.gravity_body(), d.qpos[7:19].copy(), d.qvel[6:18].copy(), t)
            s.kp, s.kd, s.lim = s.policy.KP, s.policy.KD, s.policy.TORQUE_LIMIT
        else:
            a = min(1.0, (t - s.t_mode) / s.BLEND); a = a * a * (3 - 2 * a)
            s.target = s.q_from + (s.stand - s.q_from) * a; s.kp, s.kd, s.lim = s.KP, s.KD, s.LIM
        s.model.opt.noslip_iterations = 3 if s.mode == 'stand' else 0      # no contact creep while standing (else 0.3-0.8 deg in the first minute)
        s.standing = s.mode == 'stand' and t - s.t_mode >= s.BLEND
    def torque(s): d = s.data; d.ctrl[:] = np.clip(s.kp * (s.target - d.qpos[7:19]) - s.kd * d.qvel[6:18], -s.lim, s.lim)

def make(robot, m, start): return (Husky if robot == 'husky' else Go2)(m, start)

def recv_all(c, n):
    b = bytearray()
    while len(b) < n:
        k = c.recv(n - len(b))
        if not k: raise ConnectionError('Unreal closed the connection')
        b += k
    return bytes(b)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--robot', required=True); ap.add_argument('--config', required=True); ap.add_argument('--log')
    a = ap.parse_args(); cfg = json.load(open(a.config)); kind = {'husky': 'husky', 'go2': 'go2'}[a.robot]
    veh = next(v for v in cfg['vehicles'] if v['kind'] == kind)
    r = make(a.robot, cfg['map'], veh['start']); r.recover = bool(cfg.get('auto_recover', False)); r.raw = cfg.get('imu_source') == 'sensor'
    print('%s: %d geoms, start %s' % (a.robot, r.model.ngeom, veh['start']), flush=True)
    t_end = time.time() + cfg.get('bridge_timeout_s', 60) * 3
    while True:
        try: c = socket.create_connection(('127.0.0.1', cfg.get('bridge_port', 12400)), timeout=5); break
        except OSError:
            if time.time() > t_end: sys.exit('no hub on port %s' % cfg.get('bridge_port', 12400))
            time.sleep(0.2)
    c.settimeout(None); c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    c.sendall(struct.pack('<II32s7d', HELLO, PER_BATCH, veh['name'].encode(), *r.data.qpos[0:7])); print('connected', flush=True)
    rows = []; busy = 0.0; b = 0
    def save(*_):
        if a.log and rows: np.savez_compressed(a.log, rows=np.array(rows), cols=np.array('step vx vy wz stop standing falls'.split()))
    signal.signal(signal.SIGTERM, lambda *_: (save(), os._exit(0))); signal.signal(signal.SIGINT, lambda *_: (save(), os._exit(0)))
    try:
        while True:
            magic, stop, batch, vx, vy, wz = struct.unpack('<IIQ3d', recv_all(c, 40)); assert magic == REQUEST and batch == b, (magic, batch, b)
            w = time.perf_counter(); out = r.batch((0.0, 0.0, 0.0) if stop else (vx, vy, wz))
            c.sendall(struct.pack('<IIQII', STATES, PER_BATCH, b * PER_BATCH + 1, (1 if r.fallen else 0) | (2 if r.standing else 0), r.falls) + out.tobytes())
            busy += time.perf_counter() - w; rows.append((b * PER_BATCH + 1, vx, vy, wz, stop, r.standing, r.falls)); b += 1
            if b % 3000 == 0: print('t %.0f s, %.2f wall s per sim s' % (b * 0.02, busy / 60), flush=True); busy = 0.0
    except (ConnectionError, OSError) as e: save(); print('stop: %s' % e, flush=True); sys.exit(3)

if __name__ == '__main__': main()
