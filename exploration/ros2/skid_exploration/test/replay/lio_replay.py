"""The ROS-version-free part of the odometry replay: one input (make_input.py) through lio_backend.launch(.py).

A driver (drive_ros1.py, drive_ros2.py) gives an adapter with
  launch_command(backend, robot, sensor) -> argv, env     the launch file with that backend
  clock(t_ns), imu(t_ns, gyro, force), cloud(t_ns, points)     publish
  ready() -> [text]      connections that are still missing ([] = all made)
  spin(seconds)          let the output callbacks run (they call Recorder.core / Recorder.final)
Two modes:
  lockstep   one scan at a time: its IMU samples, the scan, the next IMU sample, then wait for its pose, moving /clock
             on by 1 ms per ms meanwhile. The result does not depend on the machine's speed: this is for the agreement
             between ROS 1 and ROS 2, and says nothing about real-time behaviour.
  realtime   every message at its own time (rate 1.0), nothing waits. Reports scans without a pose and the time from
             publishing a scan to receiving its pose.
"""
import json
import os
import signal
import subprocess
import time

import numpy as np

NS = 1000000000
MS = 1000000
PROCESS = {'fastlio': 'fastlio_mapping', 'bievr': 'process_topics', 'kissimu': 'kiss_imu_node'}


class Recorder(object):
    def __init__(self):
        self.core_out, self.final_out = [], []   # (stamp ns, wall s, x y z qx qy qz qw)

    @staticmethod
    def row(t_ns, p, q):
        return [t_ns, time.time(), p.x, p.y, p.z, q.x, q.y, q.z, q.w]

    def core(self, t_ns, p, q):
        self.core_out.append(self.row(t_ns, p, q))

    def final(self, t_ns, p, q):
        self.final_out.append(self.row(t_ns, p, q))


def descendants(pid):
    children = {}
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                with open('/proc/%s/stat' % d) as f:
                    children.setdefault(int(f.read().rsplit(')', 1)[1].split()[1]), []).append(int(d))
            except (OSError, IndexError):
                pass
    out, todo = [], [pid]
    while todo:
        for c in children.get(todo.pop(), []):
            out.append(c)
            todo.append(c)
    return out


def cpu_s(pid):
    try:
        with open('/proc/%d/stat' % pid) as f:
            x = f.read().rsplit(')', 1)[1].split()
        return (int(x[11]) + int(x[12])) / float(os.sysconf('SC_CLK_TCK'))
    except (OSError, IndexError):
        return float('nan')


def backend_pid(launch_pid, backend):
    for p in descendants(launch_pid):
        try:
            with open('/proc/%d/cmdline' % p) as f:
                if PROCESS[backend] in f.read():
                    return p
        except OSError:
            pass
    return None


def run(adapter, rec, backend, robot, sensor, in_dir, out_dir, realtime=False, seconds=None, log=print):
    os.makedirs(out_dir, exist_ok=True)
    imu_t, imu = np.load(os.path.join(in_dir, 'imu_t.npy')), np.load(os.path.join(in_dir, 'imu.npy'))
    scans = np.load(os.path.join(in_dir, 'scans.npy'))
    points = np.load(os.path.join(in_dir, 'points.npy'), mmap_mode='r')
    scans = scans[scans[:, 0] < imu_t[-1]]   # a scan needs an IMU sample after it: the last ones of a recording may not
    if seconds:
        scans = scans[scans[:, 0] < scans[0, 0] + int(seconds * NS)]
    argv, env = adapter.launch_command(backend, robot, sensor)
    log('launch: ' + ' '.join(argv))
    out = open(os.path.join(out_dir, 'launch.log'), 'w')
    proc = subprocess.Popen(argv, env=env, stdout=out, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    clock = [int(imu_t[0]) - 2 * NS]
    try:
        end = time.time() + 60
        while time.time() < end and adapter.ready():
            if proc.poll() is not None:
                raise RuntimeError('the launch ended with code %d before it was connected (launch.log)' % proc.returncode)
            clock[0] += 50 * MS if clock[0] < imu_t[0] - NS else 0
            adapter.clock(clock[0])
            adapter.spin(0.05)
        missing = adapter.ready()
        if missing:
            raise RuntimeError('not connected: %s' % missing)
        settle = time.time() + 2.0
        while time.time() < settle:
            adapter.clock(clock[0])
            adapter.spin(0.05)
        pid = backend_pid(proc.pid, backend)
        cpu0, wall0, load = cpu_s(pid), time.time(), [os.getloadavg()[0]]
        sent = {}
        result = {'backend': backend, 'mode': 'realtime' if realtime else 'lockstep', 'scans': len(scans)}
        if realtime:
            play(adapter, imu_t, imu, scans, points, sent, load, proc)
        else:
            result['timeouts'] = step(adapter, rec, imu_t, imu, scans, points, sent, load, clock, proc, log)
        result['wall_s'] = time.time() - wall0
        result['cpu_ms_per_scan'] = 1e3 * (cpu_s(pid) - cpu0) / len(scans)
        settle = time.time() + (3.0 if realtime else 1.0)
        while time.time() < settle:
            clock[0] = max(clock[0], int(scans[-1, 0])) + MS
            adapter.clock(clock[0])
            adapter.spin(0.001)
        result['launch_alive'] = proc.poll() is None
        summary(result, rec, scans, sent, load, realtime)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)   # the launch's own process group
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        out.close()
    for name, rows in (('core', rec.core_out), ('final', rec.final_out)):
        np.save(os.path.join(out_dir, name + '_t.npy'), np.array([r[0] for r in rows], dtype=np.int64))
        np.save(os.path.join(out_dir, name + '.npy'), np.array([r[1:] for r in rows]).reshape(len(rows), 8))
    np.save(os.path.join(out_dir, 'sent.npy'), np.array([[t, w] for t, w in sent.items() if t != 'late_ms'], dtype=np.float64))
    with open(os.path.join(out_dir, 'summary.json'), 'w') as f:
        json.dump(result, f, indent=1)
    return result


def step(adapter, rec, imu_t, imu, scans, points, sent, load, clock, proc, log):
    i, timeouts = 0, []
    for k, (t, start, n) in enumerate(scans):
        while i < len(imu_t) and imu_t[i] <= t:
            adapter.imu(int(imu_t[i]), imu[i, :3], imu[i, 3:6])
            i += 1
        sent[int(t)] = time.time()
        adapter.cloud(int(t), points[start:start + n])
        if i < len(imu_t):                            # a backend takes a scan once the IMU has passed its stamp
            adapter.imu(int(imu_t[i]), imu[i, :3], imu[i, 3:6])
            i += 1
        clock[0] = max(clock[0], int(t))
        began = time.time()
        limit = 10.0 if rec.core_out else 0.2         # the first scans initialise the backend and give no pose
        last = began
        while not (rec.core_out and abs(rec.core_out[-1][0] - t) <= MS):
            now = time.time()
            if now - last > 2.0:                      # the whole container was paused: not a slow backend
                began += now - last
            last = now
            if time.time() - began > limit:
                if limit > 1.0:                       # not in the initialisation
                    timeouts.append(k)
                break
            clock[0] += MS
            adapter.clock(clock[0])
            adapter.spin(0.001)
        if proc.poll() is not None:
            raise RuntimeError('the launch ended with code %d at scan %d (launch.log)' % (proc.returncode, k))
        if k % 100 == 0:
            load.append(os.getloadavg()[0])
        if k % 1000 == 0:
            log('scan %d/%d' % (k, len(scans)))
        if len(timeouts) > 20:
            raise RuntimeError('no pose for 20 scans; first ones: %s' % timeouts[:5])
    return timeouts


def play(adapter, imu_t, imu, scans, points, sent, load, proc):
    last = scans[-1, 0]
    m = int(np.searchsorted(imu_t, last, side='right')) + 1
    imu_t = imu_t[:m]
    ticks = np.arange(imu_t[0], max(last, imu_t[-1]) + 2 * MS, 2 * MS)   # /clock at 500 Hz
    events = sorted([(int(t), 0, 0) for t in ticks] + [(int(t), 1, i) for i, t in enumerate(imu_t)] +
                    [(int(t), 2, k) for k, t in enumerate(scans[:, 0])])
    wall0, t0 = time.time() + 0.2, events[0][0]
    for t, kind, i in events:
        due = wall0 + (t - t0) * 1e-9
        while True:
            left = due - time.time()
            if left <= 0:
                break
            adapter.spin(min(left, 0.002))
        if kind == 0:
            adapter.clock(t)
        elif kind == 1:
            adapter.imu(t, imu[i, :3], imu[i, 3:6])
        else:
            start, n = scans[i, 1:]
            sent[t] = time.time()
            adapter.cloud(t, points[start:start + n])
            if i % 50 == 0:
                load.append(os.getloadavg()[0])
                if proc.poll() is not None:
                    raise RuntimeError('the launch ended with code %d (launch.log)' % proc.returncode)
    sent['late_ms'] = 1e3 * (time.time() - (wall0 + (events[-1][0] - t0) * 1e-9))


def backlog(stamps, sent, received, out, k, first):
    """From this process's own wall times of publishing a scan and receiving its pose, from the first pose on. Waiting =
    scans published and without a pose yet, counted at each publication (the scan just published not counted); delay =
    age of the oldest of them. A scan that never gets a pose counts until the end."""
    pub = np.array([sent[int(t)] for t in stamps])
    got = np.full(len(stamps), np.inf)
    ok = np.abs(stamps[k] - out) <= MS
    got[k[ok]] = received[ok]
    pub, got = pub[first:], got[first:]
    waiting = np.array([np.count_nonzero(got[:i] > t) for i, t in enumerate(pub)])
    age = np.array([t - pub[:i][got[:i] > t][0] if n else 0.0 for i, (t, n) in enumerate(zip(pub, waiting))])
    have = np.isfinite(got)
    x, y = pub[have] - pub[0], 1e3 * (got - pub)[have]
    window = [float(y[(x >= a) & (x < a + 30)].mean()) for a in range(0, int(x[-1]) + 1, 30) if np.any((x >= a) & (x < a + 30))]
    return {'waiting_max': int(waiting.max()), 'delay_max_s': float(age.max()), 'waiting_at_end': int(waiting[-1]),
            'ms_per_30s': window, 'slope_ms_per_min': float(60 * np.polyfit(x, y, 1)[0])}


def summary(result, rec, scans, sent, load, realtime):
    stamps = scans[:, 0]
    result['load_1min'] = {'mean': float(np.mean(load)), 'max': float(np.max(load))}
    for name, rows in (('core', rec.core_out), ('final', rec.final_out)):
        out = np.array(sorted(r[0] for r in rows), dtype=np.int64)
        if not len(out):
            result[name] = {'poses': 0}
            continue
        # the scan each pose belongs to (a backend's stamp can be 1 ns off its scan's)
        k = np.clip(np.searchsorted(stamps, out - MS), 0, len(stamps) - 1)
        have = np.zeros(len(stamps), bool)
        have[k[np.abs(stamps[k] - out) <= MS]] = True
        first = int(np.argmax(have))
        result[name] = {'poses': len(out), 'first_scan': first, 'scans_without_pose_after_first':
                        int(np.count_nonzero(~have[first:]))}
        if realtime:
            wall = {r[0]: r[1] for r in rows}
            ms = np.array([1e3 * (wall[int(o)] - sent[int(stamps[j])]) for o, j in zip(out, k)
                           if abs(stamps[j] - o) <= MS])
            result[name]['scan_to_pose_ms'] = {'mean': float(ms.mean()), 'p95': float(np.percentile(ms, 95)),
                                               'max': float(ms.max())}
            if name == 'core':
                result[name]['backlog'] = backlog(stamps, sent, np.array([wall[int(o)] for o in out]), out, k, first)
    if realtime:
        result['player_late_at_end_ms'] = sent.get('late_ms')
