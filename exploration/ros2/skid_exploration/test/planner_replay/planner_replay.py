"""The ROS-version-free part of the planner replay: gbplanner_node on robot2's recorded cloud and poses (make_input.py).

An adapter (drive_ros1.py, drive_ros2.py) gives
  start(params, remaps) -> Popen      gbplanner_node in /robot2 with these parameters ({'A/B': value}) and remaps
  ready() -> [text]                   connections and services still missing
  elevation(t_ns, centre, cells)      the elevation map (make_elevation.py)
  clock(t_ns)                         /clock (also called from a second thread)
  scan(t_ns, odometry, sensor, points)   odometry, the sensor's pose and the cloud of one scan
  barrier()                           returns when the node has answered a service call made after the scan
  plan() -> (status, n x 7 path)      the planner service (gbplanner_ros), as the planner control interface calls it
  map() -> (block indices, voxels)    the TSDF layer the node publishes
  known, status                       messages received on gbplanner/coop/known (cells) and gbplanner/coop/status (text)
One scan at a time, and the planner is called every `every` scans at the pose it then has, whatever it answered before:
the robot follows the recording, not the plan. This compares two builds of the planner on the same input. It says nothing
about real-time behaviour, and the paths are not those of the recorded run (its random seed was not recorded).
The clock runs at wall rate while the node is busy, because GBPlanner grows its global graph for 0.1 s of ROS time every
0.5 s and never returns from that when the clock stands still; the stamps move back by the time this takes. `frozen` keeps
the clock still: only for a build in which that loop has a fixed count.
"""
import json
import math
import os
import re
import signal
import subprocess
import threading
import time

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

NS = 1000000000
ROBOT = 'robot2'
HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..', 'envs', 'common', 'ros1', 'skid_hardware', 'config',
                                      'gbplanner', 'anymal_c', 'gbplanner3'))
R = '/%s/' % ROBOT
# gbplanner.launch (ROS 1), the planner node's remaps
REMAPS = {'odometry': R + 'gbplanner/odometry', 'pointcloud': R + 'sensor_scan', 'transform': R + 'gbplanner/sensor_transform',
          'elevation_map': R + 'gbplanner/elevation_map', '/gbplanner_path': R + 'gbplanner/planned_path',
          '/robot_status': R + 'gbplanner/robot_status',
          '/traversability_estimation/untraversable_polygon': R + 'gbplanner/untraversable_polygon'}


def evaluate(v):
    """rosparam's rad(...) / deg(...) expressions."""
    if isinstance(v, str):
        m = re.fullmatch(r'\s*(rad|deg)\(([-+*/. 0-9pi()]*)\)\s*', v)
        if not m:
            return v
        x = float(eval(m.group(2), {'pi': math.pi, '__builtins__': {}}))   # numbers, pi and + - * / ( ) only
        return x if m.group(1) == 'rad' else x * math.pi / 180.0
    if isinstance(v, list):
        out = [evaluate(x) for x in v]
        if out and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in out) and any(
                isinstance(x, float) for x in out):
            out = [float(x) for x in out]
        return out
    if isinstance(v, dict):
        return {k: evaluate(x) for k, x in v.items()}
    return v


def flat(d, prefix=''):
    out = {}
    for k, v in d.items():
        out.update(flat(v, prefix + k + '/') if isinstance(v, dict) else {prefix + k: v})
    return out


def parameters(tree_xml, coop=True):
    """The planner's parameters in the kept run anchor_run_wv6I2V (its scene_profile_env.txt through gbplanner.launch):
    campus bounds, 0.5 m/s, ART navigation; the RSSI guidance and the cooperative stage are on, but nothing feeds them."""
    p = {}
    for name in ('gbplanner_config.yaml', 'voxblox_config.yaml'):
        with open(os.path.join(CONFIG, name)) as f:
            p.update(flat(evaluate(yaml.safe_load(f))))
    frame = ROBOT + '/map'
    p.update({'behavior_tree_path': tree_xml, 'world_frame': frame, 'PlanningParams/global_frame_id': frame,
              'PlanningParams/cute_travel_map_topic': R + 'gbplanner/travel_map', 'PlanningParams/v_max': 0.5,
              'PlanningParams/v_homing_max': 0.5, 'BoundedSpaceParams/Global/min_val': [-460.0, -460.0, -65.0],
              'BoundedSpaceParams/Global/max_val': [460.0, 460.0, 65.0], 'PlanningParams/geofence_checking_enable': True,
              'PlanningParams/geofence_clear_start': True, 'GeofenceParams/AreaList': [], 'update_mesh_every_n_sec': 0.0})
    if coop:
        q = 'PlanningParams/'
        p.update({q + 'rssi_enable': True, q + 'rssi_cue_topic': R + 'gbplanner/rssi_cue',
                  q + 'rssi_status_topic': R + 'gbplanner/rssi_status', q + 'rssi_weight_max': 1.0,
                  q + 'rssi_frontier_lambda': 1.0, q + 'rssi_target_topic': R + 'gbplanner/rssi_target',
                  q + 'rssi_ascent_signal': 0.3, q + 'rssi_revisit_radius': -1.0, q + 'rssi_stall_check': True,
                  q + 'rssi_whole_team': True, q + 'rssi_whole_team_topic': R + 'rssi_post_join_guidance',
                  q + 'rssi_release_fix': True, q + 'coop_enable': True, q + 'coop_cbba': True, q + 'coop_speed': 'achieved',
                  q + 'coop_route_gate': True, q + 'coop_gate_fallback': True, q + 'coop_target_local': True,
                  q + 'coop_own_map_fallback': False})
    return p


def load(in_dir):
    """Scans with a pose (stamp, first point, points), {stamp: base pose}, the sensor's mount, all points."""
    pose = {int(b[0]): b[1:] for b in np.load(os.path.join(in_dir, 'body.npy'))}
    scans = [s for s in np.load(os.path.join(in_dir, 'scans.npy')) if int(s[0]) in pose]
    return scans, pose, np.load(os.path.join(in_dir, 'sensor.npy')), np.load(os.path.join(in_dir, 'points.npy'), mmap_mode='r')


def sensor_pose(body, sensor):
    """<robot>/map -> LiDAR: <robot>/state_estimation of a run."""
    q = Rotation.from_quat(body[3:7])
    return np.r_[body[:3] + q.apply(sensor[:3]), (q * Rotation.from_quat(sensor[3:7])).as_quat()]


def planner_odometry(pose, offset_x=0.25):
    """gbplanner_robot_bridge.py's gbplanner/odometry: the LiDAR pose, x and y moved back to the body's centre."""
    x, y, z, w = pose[3:7]
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    out = np.array(pose, dtype=float)
    out[0] -= offset_x * math.cos(yaw)
    out[1] -= offset_x * math.sin(yaw)
    return out


def transform(pose, pts):
    out = np.array(pts, dtype=np.float32)
    out[:, :3] = Rotation.from_quat(pose[3:7]).apply(out[:, :3]) + pose[:3]
    return out


def put(pose, x):
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in x[:3])
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in x[3:7])


class ReplayClock(object):
    """/clock: jumps to the next scan; inside `with`, it also runs at wall rate (unless frozen)."""

    def __init__(self, publish, t, frozen, step=0.005):
        self.publish, self.t, self.frozen, self.step = publish, t, frozen, step
        self.lock, self.busy, self.end = threading.Lock(), threading.Event(), False
        self.delay = 0                        # how far the clock is behind the recording's stamps
        self.thread = threading.Thread(target=self.tick)
        self.thread.daemon = True
        self.thread.start()

    def tick(self):
        while not self.end:
            if not self.busy.wait(0.1):
                continue
            began = time.time()
            time.sleep(self.step)
            with self.lock:
                if self.busy.is_set():
                    self.t += int((time.time() - began) * NS)
                    self.publish(self.t)

    def to(self, recorded):
        with self.lock:
            self.delay = max(self.delay, self.t - recorded)
            self.t = recorded + self.delay
            self.publish(self.t)
            return self.t

    def __enter__(self):
        if not self.frozen:
            self.busy.set()

    def __exit__(self, *_):
        with self.lock:
            self.busy.clear()

    def close(self):
        self.end = True
        self.thread.join()


def run(adapter, in_dir, out_dir, tree_xml, every=50, seconds=None, first=30, frozen=False, log=print):
    os.makedirs(out_dir, exist_ok=True)
    scans, body, sensor, points = load(in_dir)
    ele_t, ele_c = np.load(os.path.join(in_dir, 'elevation_t.npy')), np.load(os.path.join(in_dir, 'elevation_c.npy'))
    elevation, last_map = np.load(os.path.join(in_dir, 'elevation.npy'), mmap_mode='r'), -1
    if seconds:
        scans = [s for s in scans if s[0] < scans[0][0] + seconds * NS]
    out = open(os.path.join(out_dir, 'node.log'), 'w')
    proc = adapter.start(parameters(tree_xml), REMAPS, out)
    plans, t0 = [], time.time()
    clock = ReplayClock(adapter.clock, int(scans[0][0]) - NS, frozen)
    try:
        end = time.time() + 60
        while adapter.ready() and time.time() < end:
            if proc.poll() is not None:
                raise RuntimeError('gbplanner_node ended with code %s at start (node.log)' % proc.returncode)
            clock.to(int(scans[0][0]) - NS)
            time.sleep(0.05)
        if adapter.ready():
            raise RuntimeError('not ready: %s' % adapter.ready())
        time.sleep(1.0)
        for k, (t, start, n) in enumerate(scans):
            pose = sensor_pose(body[int(t)], sensor)
            now = clock.to(int(t))
            time.sleep(0.005)
            with clock:
                adapter.barrier()                                    # the timers of this step, before its data
            e = int(np.searchsorted(ele_t, t, side='right')) - 1     # the newest elevation map of that time
            if e >= 0 and e != last_map:
                adapter.elevation(int(ele_t[e]) + clock.delay, ele_c[e], elevation[e])
                last_map = e
            adapter.scan(now, planner_odometry(pose), pose, points[start:start + n])
            with clock:
                adapter.barrier()
            if proc.poll() is not None:
                raise RuntimeError('gbplanner_node ended with code %s at scan %d (node.log)' % (proc.returncode, k))
            if k >= first and (k - first) % every == 0:
                began = time.time()
                with clock:
                    status, path = adapter.plan()
                plans.append({'scan': k, 't': t * 1e-9, 'status': int(status), 'path': np.asarray(path).tolist(),
                              'wall_s': round(time.time() - began, 3)})
                log('t %.1f plan %d: status %s, %d poses, %.2f s' % (t * 1e-9, len(plans), status, len(path),
                                                                     plans[-1]['wall_s']))
        with clock:
            blocks, voxels = adapter.map()
            services = adapter.services()
    finally:
        clock.close()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        out.close()
    np.save(os.path.join(out_dir, 'blocks.npy'), blocks)
    np.save(os.path.join(out_dir, 'voxels.npy'), voxels)
    known = [np.asarray(c) for c in adapter.known]
    np.save(os.path.join(out_dir, 'known.npy'), np.vstack(known) if known else np.zeros((0, 4)))
    with open(os.path.join(out_dir, 'plans.json'), 'w') as f:
        json.dump(plans, f)
    with open(os.path.join(out_dir, 'status.jsonl'), 'w') as f:
        f.write('\n'.join(adapter.status) + '\n')
    res = {'scans': len(scans), 'plans': len(plans), 'with_path': sum(1 for p in plans if len(p['path']) > 1),
           'map_blocks': int(len(blocks)), 'observed_voxels': int(np.count_nonzero(voxels[:, 1] > 0)) if len(voxels) else 0,
           'known_messages': len(known), 'status_lines': len(adapter.status), 'services': services,
           'clock_delay_s': round(clock.delay * 1e-9, 2),
           'wall_s': round(time.time() - t0, 1)}
    with open(os.path.join(out_dir, 'summary.json'), 'w') as f:
        json.dump(res, f, indent=1)
    return res
