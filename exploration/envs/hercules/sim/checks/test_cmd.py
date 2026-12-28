"""test_cmd.py [out.json]: commands track, 0.5 s timeout (N6), slow reader (N8). Prints one line per check."""
import sys, time, json, numpy as np
sys.path.insert(0, '/work/hardening'); from hercules_client import *
h = Hercules(); V = ('Husky1', 'Go2', 'Drone1'); R = {}
def run(sec, cmds):                       # send at ~20 Hz lockstep, return the pose history of that time
    t0 = h.time_ns(); last = 0
    while True:
        t = h.time_ns()
        if t - t0 >= sec * 1e9: break
        if t - last >= 5e7:
            last = t
            for v, c in cmds.items(): last_cmd[v] = h.command(v, **c)
        time.sleep(0.002)
    return t0
last_cmd = {}
def hist(v, t0): return h.pose_since(v, t0)
def zup(p): return p['data'][:, 0:3] * [1, -1, -1], quat_ned_to_zup(p['data'][:, 3:7]), p['data'][:, 7:10] * [1, -1, -1], p['data'][:, 10:13] * [1, -1, -1]
run(3, {'Drone1': dict(vz=-2.0, world_frame=True)}); print('drone height after 3 s at -2 m/s NED:', -h.pose_since('Drone1', h.time_ns() - 10**7)['data'][-1, 2])
for name, c in (('forward', dict(Husky1=dict(vx=0.8), Go2=dict(vx=0.8), Drone1=dict(vx=2.0))), ('yaw+ (clockwise, NED)', {v: dict(yaw_rate=0.6) for v in V}), ('go2 right / drone right', dict(Go2=dict(vy=0.4), Drone1=dict(vy=1.0)))):
    t0 = run(5, c); time.sleep(0)
    for v in c:
        p, q, vel, w = zup(hist(v, t0)); n = len(p) // 2; yaw = np.arctan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2]**2 + q[:, 3]**2))
        f = vel[n:, 0] * np.cos(yaw[n:]) + vel[n:, 1] * np.sin(yaw[n:]); l = -vel[n:, 0] * np.sin(yaw[n:]) + vel[n:, 1] * np.cos(yaw[n:])
        print('%-24s %-7s forward %.3f left %.3f m/s, yaw rate %.3f rad/s (z up), up_z min %.3f' % (name, v, f.mean(), l.mean(), w[n:, 2].mean(), (1 - 2 * (q[:, 1]**2 + q[:, 2]**2)).min()))
    # timeout: say nothing any more
    lc = dict(last_cmd); 
    while h.time_ns() - max(lc.values()) < 4e9: time.sleep(0.02)
    st = h.status()['vehicles']
    for v in c:
        a = hist(v, lc[v]); t = (a['t'].astype(float) - lc[v]) * 1e-9; sp = np.linalg.norm(a['data'][:, 7:10], axis=1); wz = np.abs(a['data'][:, 12])
        stop = (st[v]['last_timeout_stop_ns'] - lc[v]) * 1e-9; slow = t[np.nonzero(sp >= 0.05)[0][-1]] if (sp >= 0.05).any() else 0.0
        ok = 0.4999 <= stop <= 0.5501 and slow <= stop + 2.0; R['%s/%s' % (name, v)] = dict(stop_after_s=stop, last_time_above_0p05=float(slow), ok=bool(ok))
        print('   timeout %-7s told to stop %.3f s after the last command, speed < 0.05 m/s from %.3f s on  %s' % (v, stop, slow, 'PASS' if ok else 'FAIL'))
info = h.info(); buf = info['vehicles']['Go2']
t0 = h.time_ns(); a = h.imu_since('Go2', t0 - 10**9); s0 = a['first_seq'] + a['count'] - 1; tl = int(a['t'][-1]); L = h.lidar_since('Go2', tl - 10**9); ls, lt = L['scans'][-1]['seq'], L['scans'][-1]['t']
need = float(sys.argv[2]) if len(sys.argv) > 2 else buf['imu_buffer_s'] + 7
while h.time_ns() - tl < need * 1e9: time.sleep(0.1)
for kind, r, seq, per in (('imu', h.imu_since('Go2', tl), s0, 5e6), ('pose', h.pose_since('Go2', tl), s0, 5e6)):
    missed = r['first_seq'] - seq - 1; miss_t = round((int(r['t'][0]) - tl) / per) - 1; g = np.unique(np.diff(r['t'].astype(np.int64)))
    ok = r['dropped'] == missed == miss_t and missed > 0 and list(g) == [5000000]; R['slow_' + kind] = dict(dropped=r['dropped'], missed=missed, ok=bool(ok))
    print('slow reader %-5s asked after %.1f s: got %d, dropped=%d, missed by seq %d, by stamp %d, steps %s  %s' % (kind, need, r['count'], r['dropped'], missed, miss_t, g, 'PASS' if ok else 'FAIL'))
r = h.lidar_since('Go2', lt); missed = r['first_seq'] - ls - 1; ok = r['dropped'] == missed == round((r['scans'][0]['t'] - lt) / 1e8) - 1 and missed > 0 and set(np.diff([c['seq'] for c in r['scans']])) == {1}
R['slow_lidar'] = dict(dropped=r['dropped'], missed=missed, ok=bool(ok)); print('slow reader lidar: got %d, dropped=%d, missed %d  %s' % (r['count'], r['dropped'], missed, 'PASS' if ok else 'FAIL'))
if len(sys.argv) > 1: json.dump(R, open(sys.argv[1], 'w'), indent=1)
