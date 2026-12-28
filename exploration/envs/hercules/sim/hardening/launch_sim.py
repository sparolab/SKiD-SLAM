#!/usr/bin/env python3
"""Headless HERCULES three-robot simulator: one command (run it through launch.sh; this file runs in the container).
Starts Unreal (Blocks, -nullrhi) and the two MuJoCo processes, writes <out>/READY when the clock runs, and exits non-zero when any part dies.
Exit codes: 0 stopped by --duration or SIGINT/SIGTERM; 10 Unreal died; 11 Go2 process died; 12 Husky process died; 13 not ready in time."""
import argparse, json, os, re, signal, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
UE = os.path.expanduser('~ue4/UnrealEngine/Engine/Binaries/Linux/UnrealEditor'); PROJ = '/work/HERCULES/Unreal/Environments/Blocks/Blocks.uproject'
PY = '/work/tools/venv/bin/python'
LIDAR = {  # channels, columns, elevation min/max [deg], mount x y z roll pitch yaw [m, deg] in the body frame (forward-left-up)
    'husky': dict(channels=64, columns=1024, elev_min_deg=-22.5, elev_max_deg=22.5, mount=[0, 0, 0.45, 0, 0, 0]),
    'go2': dict(channels=40, columns=512, elev_min_deg=-7.0, elev_max_deg=52.0, mount=[0, 0, 0.15, 0, 0, 0]),
    'drone': dict(channels=40, columns=512, elev_min_deg=-7.0, elev_max_deg=52.0, mount=[0, 0, 0.15, 0, 0, 0])}
IMU = {'husky': [0.19, 0.0, 0.149], 'go2': [-0.02557, 0.0, 0.04232], 'drone': [0.0, 0.0, 0.0]}
IMU_DEFAULT = 'gyro_density=0.00017,acc_density=0.0018,gyro_bias_walk=1e-5,acc_bias_walk=1e-4'
# Simple bodies: overall size [m] (cylinder: diameter, diameter, height) and centre in the body frame (forward-left-up). Used for the robot distances always,
# and seen by the other robots' LiDARs with --robot-bodies. Husky: Clearpath data sheet 0.99 x 0.67 x 0.39, wheels on the ground. Go2: Unitree, standing
# 0.70 x 0.31 x 0.40, legs included. Drone: bounding box of the visible AirSim quadrotor mesh, measured with rays.
BODY = {'husky': dict(shape='box', size=[0.99, 0.67, 0.39], centre=[0.0, 0.0, 0.0627]), 'go2': dict(shape='box', size=[0.70, 0.31, 0.40], centre=[0.0, 0.0, -0.117]),
        'drone': dict(shape='box', size=[0.98, 0.98, 0.30], centre=[0.0, 0.0, -0.043])}
NAME = {'husky': 'Husky1', 'go2': 'Go2', 'drone': 'Drone1'}; KEY = {'husky': 'robot1_husky', 'go2': 'robot2_go2', 'drone': 'robot3_drone'}
STAND_Z = {'husky': 0.137, 'go2': 0.30, 'drone': 0.30}   # body origin above the ground at the start (settles in the first second)

def args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--map', help='map JSON (boxes/cylinders, z up); without it: an empty flat ground')
    p.add_argument('--out', required=True, help='run folder (logs, hub.json, settings.json, READY)')
    for r in ('husky', 'go2', 'drone'):
        p.add_argument('--start-' + r, type=float, nargs='+', metavar='V', help='x y yaw_deg [ground_z] (default: "starts" in the map)')
        p.add_argument('--lidar-' + r, default='', help='comma list key=value over the default, e.g. channels=32,columns=1024,elev_min_deg=-15,range_m=60; "off" disables')
    p.add_argument('--seed', type=int, default=0, help='seed of the IMU and LiDAR noise')
    p.add_argument('--range', type=float, default=60.0, help='LiDAR range [m], all robots'); p.add_argument('--lidar-hz', type=float, default=10.0)
    p.add_argument('--robot-bodies', action='store_true', help="show each robot as a box in the other robots' LiDAR scans (default off: only the drone's mesh is visible)")
    p.add_argument('--max-rtf', type=float, default=1.0, help='speed cap (sim s per wall s); 0 = as fast as possible')
    p.add_argument('--imu-noise', action='store_true', help='add IMU noise to all robots (default off)')
    p.add_argument('--noise-preset', metavar='FILE', help='JSON with IMU and LiDAR noise per robot (presets/*.json); switches that noise on. Options on the command line win over it. A copy is put in the run folder')
    p.add_argument('--imu-noise-params', help='default ' + IMU_DEFAULT + '; rad/s/sqrt(Hz), m/s2/sqrt(Hz), rad/s2/sqrt(Hz), m/s3/sqrt(Hz); default for all robots. Also: gyro_bias=x/y/z, acc_bias=x/y/z (constant start bias, axes as in the replies), gyro_bias_std, acc_bias_std (start bias drawn per axis from the seed)')
    for r in ('husky', 'go2', 'drone'): p.add_argument('--imu-noise-' + r, default='', metavar='K=V,...', help='IMU noise of this robot only: values over --imu-noise-params, and switches it on; "off" switches it off')
    p.add_argument('--command-timeout', type=float, default=0.5); p.add_argument('--sample-buffer-s', type=float, default=60.0); p.add_argument('--scan-buffer-s', type=float, default=5.0)
    p.add_argument('--auto-recover', action='store_true', help='put a fallen Go2/Husky upright again (a teleport; default off, a fall is only reported)')
    p.add_argument('--duration', type=float, default=0, help='wall seconds, 0 = until stopped'); p.add_argument('--ready-timeout', type=float, default=240)
    p.add_argument('--corelimit', type=int, default=8); p.add_argument('--bridge-port', type=int, default=12400)
    p.add_argument('--keep-level', type=float, nargs=3, metavar=('X', 'Y', 'Z'), help='test option: keep the Blocks level; map origin at this Unreal position [cm]')
    return p.parse_args()

def kv(s): return {k: ([float(x) for x in v.split('/')] if '/' in v else float(v) if '.' in v or 'e' in v else int(v)) for k, v in (x.split('=') for x in s.split(',') if x)}

NOISE_KEYS = dict(gyro_density=1, acc_density=1, gyro_bias_walk=1, acc_bias_walk=1, gyro_bias_std=1, acc_bias_std=1, gyro_bias=3, acc_bias=3)
def check_noise(n, where):
    for k, v in n.items():
        if k not in NOISE_KEYS: sys.exit('IMU noise (%s): unknown value "%s" (known: %s)' % (where, k, ', '.join(NOISE_KEYS)))
        if (len(v) if isinstance(v, list) else 1) != NOISE_KEYS[k]: sys.exit('IMU noise (%s): %s needs %d value(s)' % (where, k, NOISE_KEYS[k]))
        if NOISE_KEYS[k] == 1 and v < 0: sys.exit('IMU noise (%s): %s is negative' % (where, k))
    return n
def imu_noise(a, r, preset):
    """Order, later wins: preset (or, without one, --imu-noise-params / its default) < --imu-noise-params given with a preset < --imu-noise-<robot>."""
    o = getattr(a, 'imu_noise_' + r); p = preset.get(r, {}).get('imu'); n = check_noise(dict(p), 'preset') if p is not None else {}
    if p is None or a.imu_noise_params: n.update(check_noise(kv(a.imu_noise_params or IMU_DEFAULT), '--imu-noise-params'))
    if o and o != 'off': n.update(check_noise(kv(o), '--imu-noise-' + r))
    return dict(n, enabled=o != 'off' and (a.imu_noise or p is not None or bool(o)))
def load_preset(a):
    if not a.noise_preset: return {}
    j = json.load(open(a.noise_preset)); robots = j['robots']
    for r, x in robots.items():
        if r not in NAME or set(x) - {'imu', 'lidar'} or set(x.get('lidar', {})) - {'range_noise_m'}: sys.exit('noise preset: unknown entry for "%s"' % r)
    dst = os.path.join(a.out, 'noise_preset.json')
    if os.path.abspath(a.noise_preset) != os.path.abspath(dst): json.dump(j, open(dst, 'w'), indent=1)
    return robots

def who_ended(P, unreal_log, t_unreal=5.0, t_robot=2.0):
    """Which part ended by itself, and why we think so. Called when at least one part has ended; decides from exit codes, not from the order in which
    the ends show up: a killed Unreal closes its connections before it shows as ended, and a killed robot takes Unreal and the other robot with it.
    Robots (hercules_robot.py): 3 = the connection to Unreal was closed, so this robot is not the cause; anything else is its own end.
    Unreal (die() in HerculesHub.cpp): 3 = the link to one robot broke (gone, silent, wrong step; the message names it), 4 = no link (port taken, a robot
    did not connect, bad HELLO; no name). Everything else is Unreal's own end: a signal, 5 configuration or map, 6 clock."""
    robots = [k for k in P if k != 'unreal']; first3 = next((k for k in robots if P[k].poll() == 3), None)
    def hub():      # (robot named by the hub's last words or None, the words)
        try: m = re.findall(r'HERCULES HUB FATAL \(exit \d+\): (.*)', open(unreal_log, errors='replace').read())
        except OSError: m = []
        n = re.search(r'bridge of (\w+)', m[-1]) if m else None
        return next((k for k in robots if n and NAME[k] == n.group(1)), None), m[-1].strip() if m else 'no message of the hub'
    def own():      # a robot with an end of its own; two at once: the one the hub names
        o = [k for k in robots if P[k].poll() not in (None, 3)]; h = hub()[0] if len(o) > 1 else None
        return h if h in o else o[0] if o else None
    def wait(done, limit):
        t = time.time()
        while not done() and time.time() - t < limit: time.sleep(0.05)
    wait(lambda: own() or P['unreal'].poll() is not None, t_unreal); k, u = own(), P['unreal'].poll()
    if k is None and u in (3, 4): wait(own, t_robot); k = own()      # the hub closed: the robot it lost may show up a little later
    if k: return k, 'it ended with %s' % P[k].returncode
    if u is None: return first3 or 'unreal', 'it closed the connection and Unreal still ran after %g s' % t_unreal
    if u not in (3, 4): return 'unreal', 'it ended with %s' % u
    n, words = hub(); return n or 'unreal', 'no robot has an end of its own; the hub said: ' + words

def main():
    a = args(); os.makedirs(a.out, exist_ok=True); ready = os.path.join(a.out, 'READY')
    if os.path.exists(ready): os.remove(ready)
    m = json.load(open(a.map)) if a.map else {'ground': {'z': 0.0}, 'boxes': [], 'bounds': [-60, -60, 60, 60], 'starts': {}}
    vehicles = []; preset = load_preset(a)
    for i, r in enumerate(('drone', 'go2', 'husky')):
        s = getattr(a, 'start_' + r) or m.get('starts', {}).get(KEY[r]) or [0.0, 4.0 * (i - 1), 0.0]
        gz = s[3] if len(s) > 3 else m.get('ground', {}).get('z', 0.0)
        o = getattr(a, 'lidar_' + r); l = dict(LIDAR[r], rate_hz=a.lidar_hz, range_m=a.range, enabled=o != 'off'); l.update(preset.get(r, {}).get('lidar', {}))
        if o and o != 'off': l.update(kv(o))
        vehicles.append(dict(name=NAME[r], alias=KEY[r][:6], kind=r, start=[s[0], s[1], gz + STAND_Z[r], s[2]], imu_offset=IMU[r], imu_noise=imu_noise(a, r, preset), body=BODY[r], lidar=l))
    hub = dict(map=m, map_file=os.path.abspath(a.map) if a.map else '', vehicles=vehicles, seed=a.seed, max_rtf=a.max_rtf, command_timeout_s=a.command_timeout,
               bridge_port=a.bridge_port, bridge_timeout_s=60, sample_buffer_s=a.sample_buffer_s, scan_buffer_s=a.scan_buffer_s, auto_recover=a.auto_recover, run_dir=os.path.abspath(a.out), robot_bodies_in_lidar=a.robot_bodies)
    if os.environ.get('HUB_EXTRA'): hub.update(json.loads(os.environ['HUB_EXTRA']))   # tests only
    if a.keep_level: hub.update(keep_level=True, origin_ue_cm=a.keep_level)
    hubp = os.path.abspath(os.path.join(a.out, 'hub.json')); json.dump(hub, open(hubp, 'w'), indent=1)
    cv = lambda x: {'VehicleType': 'ComputerVision', 'AutoCreate': True, 'X': x, 'Y': 0, 'Z': 0, 'Sensors': {}}
    st = {'SettingsVersion': 2.0, 'SimMode': 'Hero', 'ClockSpeed': 1.0, 'ViewMode': 'NoDisplay', 'LocalHostIp': os.environ.get('HERC_BIND', '127.0.0.1'), 'HerculesLockstepClock': True, 'HerculesLockstepStepMs': 5.0,
          'Vehicles': {'Drone1': {'VehicleType': 'SimpleFlight', 'AutoCreate': True, 'X': 0, 'Y': 0, 'Z': 0, 'Sensors': {}}, 'Go2': cv(-4), 'Husky1': cv(-8)}}
    stp = os.path.abspath(os.path.join(a.out, 'settings.json')); json.dump(st, open(stp, 'w'), indent=1)
    env = dict(os.environ, LD_LIBRARY_PATH='/work/vk/install/lib'); P = {}
    def start(name, cmd, **k): P[name] = subprocess.Popen(cmd, stdout=open(os.path.join(a.out, name + '.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True, **k)
    start('unreal', [UE, PROJ, '-game', '-nosound', '-unattended', '-log', '-nullrhi', '-corelimit=%d' % a.corelimit, '-benchmark', '-fps=200',
                     '-settings=' + stp, '-HerculesHub=' + hubp], env=env, cwd=os.path.dirname(PROJ))
    for r in ('go2', 'husky'): start(r, [PY, os.path.join(HERE, 'hercules_robot.py'), '--robot', r, '--config', hubp, '--log', os.path.join(a.out, 'mj_%s.npz' % r)], cwd=HERE)
    json.dump({k: p.pid for k, p in P.items()}, open(os.path.join(a.out, 'pids.json'), 'w'))
    stop = []; signal.signal(signal.SIGTERM, lambda *_: stop.append(1)); signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    code, t0, t_ready, cl = 0, time.time(), None, None
    from hercules_client import Hercules
    while True:
        dead = [k for k, p in P.items() if p.poll() is not None]
        if dead:
            k, why = who_ended(P, os.path.join(a.out, 'unreal.log')); code = {'unreal': 10, 'go2': 11, 'husky': 12}[k]
            print('DEAD: %s (codes %s) -> exit %d; %s' % (k, {x: p.returncode for x, p in P.items() if p.poll() is not None}, code, why), flush=True); break
        if stop: print('stopped by signal', flush=True); break
        if t_ready is None:
            try:
                cl = cl or Hercules(timeout=5); s = cl.status()
                if s['ready']: t_ready = time.time(); open(ready, 'w').write('%.1f\n' % (t_ready - t0)); print('READY after %.1f s' % (t_ready - t0), flush=True)
            except (OSError, RuntimeError): cl = None
            if t_ready is None and time.time() - t0 > a.ready_timeout: print('not ready in %.0f s -> exit 13' % a.ready_timeout, flush=True); code = 13; break
        elif a.duration and time.time() - t_ready > a.duration: print('duration reached', flush=True); break
        time.sleep(0.25)
    if os.path.exists(ready): os.remove(ready)
    if P['unreal'].poll() is None:                 # last step and last files (robot_distances.json) before the kill
        try: Hercules(timeout=5).call('herculesFinish')
        except (OSError, RuntimeError): pass
    for k in ('unreal', 'go2', 'husky'):          # the MuJoCo processes save their logs when Unreal closes the connection or on SIGTERM
        if P[k].poll() is None: P[k].send_signal(signal.SIGTERM if k != 'unreal' else signal.SIGKILL)
        try: P[k].wait(20)
        except subprocess.TimeoutExpired: os.killpg(P[k].pid, signal.SIGKILL); P[k].wait()
        try: os.killpg(P[k].pid, signal.SIGKILL)
        except ProcessLookupError: pass
    sys.exit(code)

if __name__ == '__main__': main()
