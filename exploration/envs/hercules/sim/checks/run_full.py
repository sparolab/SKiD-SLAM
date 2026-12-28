#!/usr/bin/env python3
"""run_full.py <outdir> [reader period s, default 0.02]: a fixed sequence (rest, take-off, straight, turns, brake) through the buffered calls, all robots at once.
One reader process per robot takes IMU, pose and LiDAR with the *Since calls and saves everything."""
import os
for k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'): os.environ[k] = '1'
import json, math, multiprocessing as mp, sys, time, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from hercules_client import *
V = ('Drone1', 'Go2', 'Husky1'); PORT = {'Drone1': 41451, 'Go2': 41453, 'Husky1': 41452}
def reader(v, out, stop, per):
    h = Hercules(PORT[v]); t0 = h.time_ns(); ti = tp = tl = t0; I, P, S, It, Pt = [], [], [], [], []; drop = [0, 0, 0]; calls = 0; c0 = time.process_time(); w0 = time.time()
    while True:
        last = stop.is_set(); a = h.imu_since(v, ti); p = h.pose_since(v, tp); l = h.lidar_since(v, tl); calls += 3
        drop[0] += a['dropped']; drop[1] += p['dropped']; drop[2] += l['dropped']
        if a['count']: ti = int(a['t'][-1]); It.append(a['t']); I.append(a['data'])
        if p['count']: tp = int(p['t'][-1]); Pt.append(p['t']); P.append(p['data'])
        for s in l['scans']: tl = s['t']; S.append(s)
        if last: break
        time.sleep(per)
    cpu = (time.process_time() - c0) / (time.time() - w0)
    np.savez(out, imu_t=np.concatenate(It), imu=np.concatenate(I), pose_t=np.concatenate(Pt), pose=np.concatenate(P), scan_t=np.array([s['t'] for s in S]), scan_seq=np.array([s['seq'] for s in S]), scan_n=np.array([s['n'] for s in S]),
             scan_pose=np.array([s['pose'] for s in S]), xyz=np.concatenate([s['xyz'] for s in S]), ch=np.concatenate([s['channel'] for s in S]), col=np.concatenate([s['column'] for s in S]), dropped=drop, calls=calls, cpu=cpu)
def main(out, per=0.02):
    os.makedirs(out, exist_ok=True); stop = mp.Event(); ut = []; ps = [mp.Process(target=reader, args=(v, os.path.join(out, v + '.npz'), stop, per)) for v in V]
    h = Hercules(); info = h.info(); json.dump(info, open(os.path.join(out, 'info.json'), 'w'), indent=1)
    for p in ps: p.start()
    time.sleep(0.5); ev = []; yaw = {}; acc = {v: 0.0 for v in V}; cmd = {}; st = dict(z=None, t=0)
    def E(n): x = h.status(); ut.append((x['now_ns'] * 1e-9, x['unreal_time_s'])); ev.append((n, h.time_ns() * 1e-9, time.time())); print('%7.2f %s' % (ev[-1][1] - ev[0][1], n), flush=True)
    def tick():
        t = h.time_ns()
        for v in V:
            p = h.pose_since(v, t - 10**7); q = quat_ned_to_zup(p['data'][-1, 3:7]); y = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2]**2 + q[3]**2))
            if v in yaw: acc[v] += (y - yaw[v] + math.pi) % (2 * math.pi) - math.pi
            yaw[v] = y
            if v == 'Drone1': st['zn'] = p['data'][-1, 2]
        for v, c in cmd.items():
            c = dict(c)
            if v == 'Drone1' and st['z'] is not None: c.update(world_frame=True, vz=float(np.clip(1.5 * (st['z'] - st['zn']), -2, 2)))
            h.command(v, **c)
        time.sleep(0.02)
    def wait(s): 
        t0 = h.time_ns()
        while h.time_ns() - t0 < s * 1e9: tick()
    g = lambda v, vx=0.0, wz=0.0: cmd.__setitem__(v, dict(vx=vx, yaw_rate=-wz))     # wz: + = left (z up)
    E('start'); wait(3); E('static'); wait(20); E('takeoff'); st['z'] = -5.0; g('Drone1'); wait(5); E('hover'); wait(5)
    E('straight'); g('Go2', .5); g('Husky1', .5); g('Drone1', 1.0); wait(8); E('stop1'); [g(v) for v in V]; wait(4)
    for name, sg in (('left', 1), ('right', -1)):
        b = dict(acc); done = set(); E(name); g('Go2', 0, sg); g('Husky1', 0, sg); g('Drone1', 0, math.radians(45) * sg); t0 = h.time_ns()
        while len(done) < 3 and h.time_ns() - t0 < 60e9:
            tick()
            for v in V:
                if v not in done and abs(acc[v] - b[v]) >= math.radians(370): done.add(v); g(v); E('%s_done_%s' % (name, v))
        E('stop_' + name); [g(v) for v in V]; wait(4)
    E('accel'); g('Go2', .8); g('Husky1', 1.0); g('Drone1', 3.0); wait(6); E('brake'); [g(v) for v in V]; wait(6); E('end')
    stop.set(); [p.join(120) for p in ps]
    r = (ev[-1][1] - ev[1][1]) / (ev[-1][2] - ev[1][2]); w = (ev[-1][1] - ev[4][1]) / (ev[-1][2] - ev[4][2])
    json.dump(dict(events=ev, rtf=r, rtf_moving=w, clock_vs_unreal=ut, c1_drift_ms_per_10min=1000 * abs((ut[-1][0] - ut[0][0]) - (ut[-1][1] - ut[0][1])) / (ut[-1][0] - ut[0][0]) * 600, status=h.status()), open(os.path.join(out, 'events.json'), 'w'), indent=1); print('RTF whole %.3f, moving part %.3f, clock vs Unreal drift %.4f ms/10 min' % (r, w, 1000 * abs((ut[-1][0] - ut[0][0]) - (ut[-1][1] - ut[0][1])) / (ut[-1][0] - ut[0][0]) * 600))
if __name__ == '__main__': main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 0.02)
