#!/usr/bin/env python3
"""Offline test of the ART navigation layer: art_planner + art_nav_adapter.py as art_nav.launch starts them, a
private ROS master, a synthetic height map, a simulated robot that follows /robot1/path_internal the way the AEDE
path follower does (no Gazebo, no LiDAR, no height_mapping_node). Needs the built workspace (art_planner_ros).

    test/art/art_nav_offline.sh OUT_DIR [--map slope|flat] [--speed 0.6]     starts the master, the nodes and this file
    ART_TEST_LAUNCH_ARGS=forward_lidar:=true test/art/art_nav_offline.sh OUT_DIR --map flat --look
                                                    the turn to a goal without a path (a forward-only LiDAR)
    test/art/art_nav_offline.sh OUT_DIR --map flat --kill_planner     (or --hang_planner: SIGSTOP, the adapter ends it)
                                                    art_planner dies (SIGSEGV) while the robot walks: roslaunch
                                                    starts it again and the robot reaches the goal
    ART_TEST_LAUNCH_ARGS=max_slope_deg:=12 test/art/art_nav_offline.sh OUT_DIR --steep
                                                    the ramp is steeper than the limit: not walked on, UNREACHABLE
    test/art/art_nav_offline.sh OUT_DIR --map flat --sticky
                                                    a strip of ground the robot does not get on (the map shows
                                                    nothing): after stuck_s the place ahead is closed, the robot
                                                    goes round it and reaches the goal
    ART_TEST_LAUNCH_ARGS=footprint_roll_deg:=4 test/art/art_nav_offline.sh OUT_DIR --map cross
                                                    ground tilted 8 degrees sideways across the straight way: the
                                                    path over it is refused, the robot goes round on level ground
    art_nav_offline_check.py --out DIR ...                                 this file alone, the nodes running

About 5 minutes. Exit code 0 if every check holds; OUT_DIR/offline_<map>.json has the checks and the states,
OUT_DIR/robot1_art_nav.jsonl the adapter's own log (every planning call).

World "slope" (as the feasibility check; the launch file sets max_slope_deg to 20 for it, --steep is the run with
a limit of 12): flat ground, a 15 deg ramp onto a 0.8 m platform between two 0.25 m
kerbs, a 1.5 m wall at x = -2 open for y < -3, a corner that was never observed. The map is published as
height_mapping_node publishes it: 20 x 20 m, 0.2 m, several layers, a circular buffer that does not start at
(0, 0), 45 % of the cells never measured, nothing measured within 1.2 m of the robot's start.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32MultiArray, Int8, MultiArrayDimension, String

ROBOT, FRAME, OFFSET_X, SENSOR_H = 'robot1', 'robot1/map', 0.25, 0.88


def world(x, y, kind):
    z = np.zeros(np.broadcast(x, y).shape, np.float32)
    if kind == 'flat':
        return z
    if kind == 'cross':
        # 8 degrees of cross slope for a robot heading +x, 3.2 m wide round y = -4, full between x = -2.5 and
        # -0.5 and fading over 1.5 m before and behind; level terraces to either side of it
        fade = np.clip((x + 4.0) / 1.5, 0.0, 1.0) * np.clip((1.0 - x) / 1.5, 0.0, 1.0)
        return (np.tan(np.radians(8.0)) * np.clip(y + 4.0, -1.6, 1.6) * fade).astype(np.float32)
    if kind == 'band':
        # the same 8 degree band, but only 6.4 m wide: beyond |y + 4| = 3.2 the ground is level at 0 again (the
        # terraces come down over 0.8 m), so there is a level way round the whole of it
        fade = np.clip((x + 4.0) / 1.5, 0.0, 1.0) * np.clip((1.0 - x) / 1.5, 0.0, 1.0)
        window = np.clip((3.2 - np.abs(y + 4.0)) / 0.8, 0.0, 1.0)
        return (np.tan(np.radians(8.0)) * np.clip(y + 4.0, -1.6, 1.6) * fade * window).astype(np.float32)
    ramp = np.clip((x - 1.0) * np.tan(np.radians(15.0)), 0.0, 0.8)
    z = np.where(np.abs(y) < 1.5, ramp, z)
    z = np.where((x > 1.0) & (np.abs(y) >= 1.5) & (np.abs(y) < 1.7), 0.25, z)
    z = np.where(x > 4.0, 0.8, z)
    z = np.where((np.abs(x + 2.0) < 0.15) & (y > -3.0), 1.5, z)
    return z.astype(np.float32)


class Sim:
    def __init__(self, a):
        self.a = a
        self.res, self.n = 0.2, 100
        xs = (np.arange(self.n) + 0.5) * self.res - 10.0
        self.x, self.y = np.meshgrid(xs, xs, indexing='ij')
        self.truth = world(self.x, self.y, a.map)
        rng = np.random.RandomState(7)
        raw = np.where(rng.rand(self.n, self.n) < 0.55, self.truth, np.nan).astype(np.float32)
        raw[(self.x < -6.0) & (self.y > 6.0)] = np.nan                       # never observed
        raw[np.hypot(self.x - a.start[0], self.y - a.start[1]) < 1.2] = np.nan   # under the robot at the start
        self.raw = raw
        self.pose = [a.start[0], a.start[1], a.start[2]]
        self.lock = threading.Lock()
        self.path, self.rec, self.idx = None, None, 0
        self.paths, self.status, self.states = [], None, []
        self.v = 0.0
        self.odom_pub = rospy.Publisher('/%s/state_estimation' % ROBOT, Odometry, queue_size=5)
        self.map_pub = rospy.Publisher('/%s/gbplanner/height_map' % ROBOT, GridMap, queue_size=1)
        self.goal_pub = rospy.Publisher('/%s/way_point' % ROBOT, PointStamped, queue_size=5)
        self.stop_pub = rospy.Publisher('/%s/final_stop' % ROBOT, Int8, queue_size=5)
        rospy.Subscriber('/%s/path_internal' % ROBOT, Path, self.on_path, queue_size=5)
        rospy.Subscriber('/%s/planner_adapter/status' % ROBOT, String, self.on_status, queue_size=20)
        self.goal = None
        self.stop = 0
        self.travel, self.stuck_s = 0.0, 0.0
        self.track = []
        rospy.Timer(rospy.Duration(0.02), self.step)
        rospy.Timer(rospy.Duration(0.2), self.slow)

    def sticky(self, x, y):
        """--sticky: a strip 0.6 m long and 1.2 m wide across the straight way, 2.5 to 3.1 m ahead of the start."""
        return self.a.sticky and 2.5 < x - self.a.start[0] < 3.1 and abs(y - self.a.start[1]) < 0.6

    def ground(self, x, y):
        i = int(np.clip((x + 10.0) / self.res, 0, self.n - 1)); j = int(np.clip((y + 10.0) / self.res, 0, self.n - 1))
        return float(self.truth[i, j])

    def on_path(self, msg):
        with self.lock:
            pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            self.path, self.rec, self.idx = pts, tuple(self.pose), 0
            self.paths.append(dict(t=time.time(), frame=msg.header.frame_id, n=len(pts),
                                   stamp_age=(rospy.Time.now() - msg.header.stamp).to_sec(),
                                   first=pts[0] if pts else None, last=pts[-1] if pts else None,
                                   length=float(sum(math.dist(p, q) for p, q in zip(pts[:-1], pts[1:])))))

    def on_status(self, msg):
        s = json.loads(msg.data)
        with self.lock:
            self.status = s
            if not self.states or self.states[-1][1] != s['state']:
                self.states.append((time.time(), s['state'], s['reason']))

    def step(self, _event):
        """The AEDE path follower's rule, without its acceleration ramp."""
        dt = 0.02
        with self.lock:
            x, y, yaw = self.pose
            v, w = 0.0, 0.0
            if self.path and self.stop < 2:
                rx, ry, ryaw = self.rec
                c, s = math.cos(ryaw), math.sin(ryaw)
                relx, rely = c * (x - rx) + s * (y - ry), -s * (x - rx) + c * (y - ry)
                pts = self.path
                while self.idx < len(pts) - 1 and math.hypot(pts[self.idx][0] - relx, pts[self.idx][1] - rely) < 0.5:
                    self.idx += 1
                dx, dy = pts[self.idx][0] - relx, pts[self.idx][1] - rely
                dis, end = math.hypot(dx, dy), math.hypot(pts[-1][0] - relx, pts[-1][1] - rely)
                diff = math.atan2(math.sin(yaw - ryaw - math.atan2(dy, dx)), math.cos(yaw - ryaw - math.atan2(dy, dx)))
                w = max(-self.a.yaw_rate, min(self.a.yaw_rate, -7.5 * diff))
                if len(pts) <= 1 or dis < 0.2:
                    w = 0.0
                if len(pts) > 1 and abs(diff) < 0.1 and dis > 0.2 and self.stop < 1:
                    v = self.a.speed * min(1.0, end / 0.85)
                if v > 0.0 and self.sticky(x + 0.4 * math.cos(yaw), y + 0.4 * math.sin(yaw)):
                    v, self.stuck_s = 0.0, self.stuck_s + dt       # walks on the spot: commanded, no progress
            self.pose = [x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + w * dt]
            self.travel += abs(v) * dt
            x, y, yaw = self.pose
            if v > 0.0 and (not self.track or math.hypot(x - self.track[-1][0], y - self.track[-1][1]) > 0.1):
                self.track.append((x, y, yaw))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = rospy.Time.now(), FRAME, 'sensor'
        o.pose.pose.position.x = x + OFFSET_X * math.cos(yaw)
        o.pose.pose.position.y = y + OFFSET_X * math.sin(yaw)
        o.pose.pose.position.z = self.ground(x, y) + SENSOR_H
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.odom_pub.publish(o)

    def slow(self, _event):
        g = GridMap()
        g.info.header.stamp, g.info.header.frame_id = rospy.Time.now(), FRAME
        g.info.resolution, g.info.length_x, g.info.length_y = self.res, 20.0, 20.0
        g.info.pose.orientation.w = 1.0
        g.layers, g.basic_layers = ['elevation', 'variance', 'n_measured'], ['elevation']
        outer, inner = 37, 81
        for k, layer in enumerate(g.layers):
            z = self.raw if k == 0 else np.zeros_like(self.raw)
            matrix = np.roll(z[::-1, ::-1], (outer, inner), axis=(0, 1))       # circular buffer, row 0 at +x
            d = Float32MultiArray()
            d.layout.dim = [MultiArrayDimension(label='column_index', size=self.n, stride=self.n * self.n),
                            MultiArrayDimension(label='row_index', size=self.n, stride=self.n)]
            d.data = matrix.T.ravel().tolist()
            g.data.append(d)
        g.outer_start_index, g.inner_start_index = outer, inner
        self.map_pub.publish(g)
        if self.goal is not None:
            p = PointStamped()
            p.header.stamp, p.header.frame_id = rospy.Time.now(), FRAME
            p.point.x, p.point.y = self.goal
            self.goal_pub.publish(p)
        self.stop_pub.publish(Int8(self.stop))

    def wait(self, what, timeout, pred):
        t0 = time.time()
        while time.time() - t0 < timeout and not rospy.is_shutdown():
            with self.lock:
                s = dict(self.status) if self.status else None
            if s is not None and pred(s):
                return True, time.time() - t0, s
            time.sleep(0.05)
        with self.lock:
            return False, time.time() - t0, dict(self.status) if self.status else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='.'); ap.add_argument('--map', default='slope')
    ap.add_argument('--speed', type=float, default=0.6); ap.add_argument('--yaw_rate', type=float, default=0.7)
    ap.add_argument('--start', type=float, nargs=3, default=[-4.5, -4.0, 0.0])
    ap.add_argument('--look', action='store_true', help='the nodes run with forward_lidar:=true')
    ap.add_argument('--kill_planner', action='store_true', help='send SIGSEGV to art_planner during the first drive')
    ap.add_argument('--hang_planner', action='store_true', help='send SIGSTOP to art_planner during the first drive')
    ap.add_argument('--steep', action='store_true', help='the nodes run with max_slope_deg:=12 (map slope)')
    ap.add_argument('--sticky', action='store_true', help='a strip the robot does not get on (map flat)')
    ap.add_argument('--rule', action='store_true',
                    help='the nodes run with slope_cross_deg:=4 slope_along_deg:=4 (maps band and cross)')
    ap.add_argument('--leave', action='store_true', help='with --rule on map band: the robot starts on the band')
    a = ap.parse_args()
    rospy.init_node('art_offline_test')
    sim = Sim(a)
    results, ok_all = [], True

    def check(name, ok, **info):
        nonlocal ok_all
        ok_all = ok_all and bool(ok)
        results.append(dict(check=name, ok=bool(ok), **info))
        print('%-4s %s %s' % ('ok' if ok else 'FAIL', name, json.dumps(info))); sys.stdout.flush()

    ok, dt, s = sim.wait('idle', 20.0, lambda s: s['state'] == 'IDLE' and s['reason'] == 'no_goal')
    check('starts IDLE without a goal', ok, after_s=round(dt, 1), reason=s and s['reason'])

    def drive(name, goal, timeout, expect_reach=True, first_s=8.0, kill=False, hang=False):
        n0, travel0 = len(sim.paths), sim.travel
        sim.goal = goal
        ok, dt, s = sim.wait('following', first_s, lambda s: s['state'] == 'FOLLOWING' and s['goal'][:2] == list(goal))
        check(name + ': FOLLOWING', ok, after_s=round(dt, 2), reason=s and s['reason'], target=s and s['target'],
              short_of_goal_m=s and s['short_of_goal_m'], clipped=s and s['clipped'])
        if kill:
            # The planner dies while the robot walks: roslaunch starts the node again (respawn) and the adapter goes
            # on with the new one. A call that hits the dead node is counted in planner_failures and the robot
            # stands on a one-pose path once its path is too old; a restart between two calls is not seen at all.
            import signal
            import xmlrpc.client
            import rosgraph
            node = '/%s/art_planner' % ROBOT

            class Quick(xmlrpc.client.Transport):
                def make_connection(self, host):
                    connection = xmlrpc.client.Transport.make_connection(self, host)
                    connection.timeout = 2.0
                    return connection

            def planner_pid():
                try:
                    uri = rosgraph.Master('/art_offline_test').lookupNode(node)
                    return xmlrpc.client.ServerProxy(uri, transport=Quick()).getPid('/art_offline_test')[2]
                except Exception:
                    return None
            pid = planner_pid()
            time.sleep(1.0)
            # hang: the process is stopped, as a planner that never answers; the adapter ends it after
            # planner_restart_s and roslaunch starts it again.
            os.kill(pid, signal.SIGSTOP if hang else signal.SIGSEGV)
            t0 = time.time()
            with sim.lock:
                calls0 = (sim.status or {}).get('calls', 0)
            ok, dt, s = sim.wait('planner back', 90.0 if hang else 40.0, lambda s: time.time() - t0 > 3.0 and
                                 s['state'] in ('FOLLOWING', 'REACHED') and s.get('calls', 0) >= calls0 + 2 and
                                 s.get('last_call_s') is not None and planner_pid() not in (None, pid))
            check(name + (': art_planner stopped answering, ended by the adapter, started again, a path again' if hang
                          else ': art_planner killed, started again, a path again'),
                  ok and (not hang or (s or {}).get('planner_restarts', 0) >= 1), after_s=round(dt, 1),
                  planner_failures=s and s.get('planner_failures'), planner_restarts=s and s.get('planner_restarts'),
                  state=s and s['state'], killed_pid=pid, new_pid=planner_pid(),
                  calls_since=s and s.get('calls', 0) - calls0)
        ok, dt, s = sim.wait('reached', timeout, lambda s: s['state'] == 'REACHED')
        with sim.lock:
            new = [p for p in sim.paths[n0:] if p['n'] >= 2]
            pose = tuple(sim.pose)
        dist = math.hypot(pose[0] - goal[0], pose[1] - goal[1])
        if expect_reach:
            check(name + ': REACHED', ok and dist < 0.4, after_s=round(dt, 1), travel_m=round(sim.travel - travel0, 2),
                  end=[round(v, 2) for v in pose], goal_distance_m=round(dist, 2), paths=len(new))
        if new:
            frames = set(p['frame'] for p in new)
            check(name + ': paths in frame vehicle, start at the robot, at most 4 m, stamp not in the future',
                  frames == {'vehicle'} and max(math.hypot(*p['first']) for p in new) < 0.5 and
                  max(p['length'] for p in new) <= 4.05 and min(p['stamp_age'] for p in new) >= 0.0,
                  n=len(new), max_first_m=round(max(math.hypot(*p['first']) for p in new), 2),
                  max_length_m=round(max(p['length'] for p in new), 2),
                  stamp_age_s=[round(min(p['stamp_age'] for p in new), 2), round(max(p['stamp_age'] for p in new), 2)])
        return ok, s

    if a.map == 'slope' and a.steep:
        # Launched with max_slope_deg:=12: the 15 deg ramp is not ground to walk on. The
        # robot goes as far as the flat ground reaches and the goal on the platform becomes UNREACHABLE.
        sim.goal = (5.0, 0.0)
        ok, dt, s = sim.wait('unreachable', 150.0, lambda s: s['state'] == 'UNREACHABLE' and s['goal'][:2] == [5.0, 0.0])
        with sim.lock:
            pose = tuple(sim.pose)
            z_end, last = sim.ground(pose[0], pose[1]), sim.paths[-1]
        check('ramp steeper than max_slope_deg: not walked on, the goal on the platform UNREACHABLE',
              ok and z_end < 0.1 and last['n'] == 1, after_s=round(dt, 1), reason=s and s['reason'],
              end=[round(v, 2) for v in pose], ground_z=round(z_end, 2), travel_m=round(sim.travel, 2))
    elif a.map == 'slope':
        drive('goal on the platform (up the ramp, not over the kerb)', (5.0, 0.0), 90.0)
        with sim.lock:
            z_end = sim.ground(sim.pose[0], sim.pose[1])
        check('robot stands on the platform', abs(z_end - 0.8) < 0.05, ground_z=round(z_end, 2))
        # 14 m round the wall from the platform, the hardest query of this map for a lazy roadmap: the first path
        # takes many calls (20 to 70 s on a machine with a load of 100 on 20 cores; UNREACHABLE is reported from
        # 20 s on, then FOLLOWING).
        # The way through the gap is 12 m long and ART needs some 40 to 70 calls of plan_time 0.4 s for it. With
        # target_max_m the robot first walks to the wall (targets on the straight line to the goal), finds no
        # target there, asks for the goal itself (goal_retry_calls) and goes round: measured 150 s in all.
        drive('goal behind the wall (through the gap)', (-4.5, 2.0), 260.0, first_s=90.0)
        # Outside the 20 m window: clipped to the window edge, the robot walks towards it.
        sim.goal = (-4.5, -30.0)
        ok, dt, s = sim.wait('clipped', 10.0, lambda s: s['state'] == 'FOLLOWING' and s['clipped'])
        check('goal outside the map window: clipped, FOLLOWING', ok, after_s=round(dt, 2), target=s and s['target'],
              reason=s and s['reason'])
        # In the corner that was never observed: no known ground near it, approached from the known side.
        sim.goal = (-8.5, 8.5)
        ok, dt, s = sim.wait('short', 15.0, lambda s: s['goal'][:2] == [-8.5, 8.5] and
                             s['state'] == 'FOLLOWING' and (s['short_of_goal_m'] or 0) > 0)
        check('goal in unobserved ground: target short of it, FOLLOWING', ok, after_s=round(dt, 2),
              target=s and s['target'], short_of_goal_m=s and s['short_of_goal_m'], reason=s and s['reason'])
        ok, dt, s = sim.wait('unreachable', 150.0, lambda s: s['state'] == 'UNREACHABLE')
        with sim.lock:
            last, pose, v_paths = sim.paths[-1], tuple(sim.pose), list(sim.paths)
        check('then UNREACHABLE at the edge of the known ground', ok, after_s=round(dt, 1), reason=s and s['reason'],
              end=[round(v, 2) for v in pose], no_path_s=s and s['no_path_s'], fails=s and s['fails'],
              rejected_goals=s and s['rejected_goals'])
        time.sleep(1.5)
        with sim.lock:
            last, pose2 = sim.paths[-1], tuple(sim.pose)
        check('UNREACHABLE: one-pose path, robot stands', last['n'] == 1 and last['frame'] == 'vehicle' and
              math.hypot(pose2[0] - pose[0], pose2[1] - pose[1]) < 0.02, last_path_poses=last['n'])
        # Inside the wall: ART finds no valid goal there; a target short of it or UNREACHABLE, never a path into it.
        sim.goal = (-2.0, 5.0)
        ok, dt, s = sim.wait('wall', 60.0, lambda s: s['goal'][:2] == [-2.0, 5.0] and
                             s['state'] in ('UNREACHABLE', 'FOLLOWING'))
        time.sleep(20.0)
        with sim.lock:
            pose, s = tuple(sim.pose), dict(sim.status)
        check('goal inside the wall: the robot stays out of it', ok and abs(pose[0] + 2.0) > 0.5,
              state=s['state'], reason=s['reason'], end=[round(v, 2) for v in pose],
              short_of_goal_m=s['short_of_goal_m'])
    elif a.rule and a.map in ('band', 'cross'):
        # Launched with slope_cross_deg:=4 slope_along_deg:=4: ART itself keeps a motion to ground that tilts by
        # at most 4 degrees across it and rises or falls by at most 4 degrees along it.
        def asked(x, y, yaw):
            """(roll, rise) in degrees the ground asks of the footprint at this pose"""
            c, s = math.cos(yaw), math.sin(yaw)
            h = [float(world(np.float64(x + fx * c - fy * s), np.float64(y + fx * s + fy * c), a.map))
                 for fx, fy in ((0.45, 0.30), (0.45, -0.30), (-0.45, 0.30), (-0.45, -0.30))]
            return (abs(math.degrees(math.atan2(0.5 * (h[0] + h[2]) - 0.5 * (h[1] + h[3]), 0.6))),
                    abs(math.degrees(math.atan2(0.5 * (h[0] + h[1]) - 0.5 * (h[2] + h[3]), 0.9))))

        def walked(skip_m=0.0):
            with sim.lock:
                track = [p for p in sim.track if math.hypot(p[0] - a.start[0], p[1] - a.start[1]) >= skip_m]
            both = [asked(*p) for p in track] or [(0.0, 0.0)]
            return track, max(b[0] for b in both), max(b[1] for b in both)
        if a.map == 'band' and a.leave:
            # The robot stands on the band where it asks 6.4 degrees of roll, 1.2 m before its end: over the limit.
            # A motion from such a start is not judged within start_free_m (1.3 m), so it walks off ahead.
            drive('goal ahead of a robot that stands on ground over the limit', (a.start[0] + 2.7, a.start[1]), 120.0,
                  first_s=60.0)
            track, roll, rise = walked(skip_m=1.3)
            check('it leaves: beyond start_free_m the ground it walked on asked 5 degrees at most',
                  asked(*a.start)[0] > 4.0 and roll <= 5.0 and rise <= 5.0, start_roll_deg=round(asked(*a.start)[0], 1),
                  worst_roll_deg=round(roll, 1), worst_rise_deg=round(rise, 1), travel_m=round(sim.travel, 2))
        elif a.map == 'band':
            # The straight way crosses 8 degrees of cross slope, the terraces beside it are entered over 8.5 degree
            # rises; the level way round the band is 13 m.
            drive('goal 6 m ahead behind a band of cross slope', (a.start[0] + 6.0, a.start[1]), 420.0, first_s=120.0)
            track, roll, rise = walked()
            far = max(abs(p[1] - a.start[1]) for p in track) if track else 0.0
            check('ART goes round the band: the ground walked on asked 5 degrees at most, across and along',
                  roll <= 5.0 and rise <= 5.0 and far > 2.4, worst_roll_deg=round(roll, 1), worst_rise_deg=round(rise, 1),
                  farthest_from_the_straight_way_m=round(far, 2), travel_m=round(sim.travel, 2),
                  straight_way_roll_deg=round(asked(-1.5, a.start[1], 0.0)[0], 1))
        else:
            # Map cross: the band has no end and the terraces beside it are reached over 8.5 degree rises only, so
            # there is no way within the limits. The goal becomes UNREACHABLE and the robot stays off the slope.
            sim.goal = (a.start[0] + 6.0, a.start[1])
            ok, dt, s = sim.wait('unreachable', 200.0, lambda s: s['state'] == 'UNREACHABLE' and
                                 s['goal'][:2] == [a.start[0] + 6.0, a.start[1]])
            time.sleep(20.0)
            track, roll, rise = walked()
            with sim.lock:
                state = sim.status and sim.status['state']
            check('no way within the limits: the goal UNREACHABLE, the robot not on ground asking over 5 degrees',
                  ok and state == 'UNREACHABLE' and roll <= 5.0 and rise <= 5.0, after_s=round(dt, 1),
                  reason=s and s['reason'], worst_roll_deg=round(roll, 1), worst_rise_deg=round(rise, 1),
                  travel_m=round(sim.travel, 2), end=[round(v, 2) for v in sim.pose])
    elif a.map == 'cross':
        # Launched with footprint_roll_deg:=4. The straight way crosses ground that asks 8 degrees of roll; the
        # adapter refuses that path, closes the pose and asks ART again until the path keeps to ground under the
        # limit (the level terraces to either side).
        def cross_slope(x, y, yaw):
            c, s = math.cos(yaw), math.sin(yaw)
            h = [float(world(np.float64(x + fx * c - fy * s), np.float64(y + fx * s + fy * c), 'cross'))
                 for fx, fy in ((0.45, 0.30), (0.45, -0.30), (-0.45, 0.30), (-0.45, -0.30))]
            return abs(math.degrees(math.atan2(0.5 * (h[0] + h[2]) - 0.5 * (h[1] + h[3]), 0.6)))
        drive('goal 6 m ahead behind a cross slope', (a.start[0] + 6.0, a.start[1]), 240.0, first_s=90.0)
        with sim.lock:
            s, track = dict(sim.status), list(sim.track)
        worst = max(cross_slope(*p) for p in track) if track else 0.0
        check('a path across the slope is refused, the robot goes round: the ground it walked on asked 5 degrees of roll at most',
              s.get('slope_events', 0) >= 1 and s['state'] == 'REACHED' and worst <= 5.0,
              slope_events=s.get('slope_events'), worst_cross_slope_deg=round(worst, 1), travel_m=round(sim.travel, 2),
              straight_way_deg=round(cross_slope(-1.5, a.start[1], 0.0), 1),
              farthest_from_the_straight_way_m=round(max(abs(p[1] - a.start[1]) for p in track), 2) if track else None)
    else:
        if a.look:
            # A LiDAR that looks forward only: a goal 0.6 m behind the robot has no measured ground within 0.5 m
            # (nothing is measured within 1.2 m of the start) and there is no nearer target, so there is no path.
            # The adapter then publishes the two-pose path on which the follower turns to the goal and stays.
            with sim.lock:
                x0, y0, yaw0 = sim.pose
            sim.goal = (x0 - 0.6 * math.cos(yaw0), y0 - 0.6 * math.sin(yaw0))
            looked, error, moved, t0 = False, math.pi, 0.0, time.time()
            while time.time() - t0 < 30.0:
                with sim.lock:
                    s, pose = (dict(sim.status) if sim.status else None), tuple(sim.pose)
                    two = bool(sim.paths) and sim.paths[-1]['n'] == 2
                looked = looked or bool(s and s.get('looking') and two)
                error = math.atan2(sim.goal[1] - pose[1], sim.goal[0] - pose[0]) - pose[2]
                error = abs(math.atan2(math.sin(error), math.cos(error)))
                moved = math.hypot(pose[0] - x0, pose[1] - y0)
                if looked and error < 0.25 and not s.get('looking'):
                    break
                time.sleep(0.05)
            time.sleep(1.5)
            with sim.lock:
                last, pose = sim.paths[-1], tuple(sim.pose)
            moved = math.hypot(pose[0] - x0, pose[1] - y0)
            check('no path to a goal behind the robot: turns to it and does not walk', looked and error < 0.25 and
                  moved < 0.15 and last['n'] == 1, after_s=round(time.time() - t0 - 1.5, 1), heading_error_rad=round(error, 2),
                  moved_m=round(moved, 2), last_path_poses=last['n'], state=s and s['state'], reason=s and s['reason'])
        drive('goal 6 m ahead on flat ground', (a.start[0] + 6.0, a.start[1]),
              150.0 if a.sticky or a.hang_planner else 60.0, kill=a.kill_planner or a.hang_planner, hang=a.hang_planner)
        if a.sticky:
            # The robot stood before the strip with a path to walk on; the adapter closed the place and ART led
            # it round. The strip is not in the map, so nothing but the missing progress can tell.
            with sim.lock:
                s, stuck_s = dict(sim.status), sim.stuck_s
            check('ground the robot does not get on: found stuck, the place closed, the goal reached round it',
                  s.get('stuck_events', 0) >= 1 and s['state'] == 'REACHED' and stuck_s >= 8.0,
                  stuck_events=s.get('stuck_events'), blocked_places=s.get('blocked_places'),
                  on_the_spot_s=round(stuck_s, 1), travel_m=round(sim.travel, 2))
            # The place opens again after block_s (the layer "traversability" leaves the map handed to ART) and
            # the planner answers the calls that follow.
            ok, dt, s = sim.wait('open again', 150.0, lambda s: s.get('blocked_places', 0) == 0)
            calls0, timeouts0 = (s or {}).get('calls', 0), (s or {}).get('timeouts', 0)
            sim.goal = (a.start[0] + 3.0, a.start[1] + 2.5)
            ok2, dt2, s2 = sim.wait('planner answers', 40.0, lambda s: s['state'] == 'REACHED' and
                                    s.get('calls', 0) >= calls0 + 3)
            check('the closed place opens again and the planner answers on',
                  ok and ok2 and s2.get('timeouts', 0) == timeouts0 and s2.get('planner_restarts', 0) == 0,
                  open_after_s=round(dt, 1), reached_after_s=round(dt2, 1), calls_since=s2 and s2.get('calls', 0) - calls0,
                  timeouts=s2 and s2.get('timeouts'), planner_restarts=s2 and s2.get('planner_restarts'),
                  state=s2 and s2['state'], reason=s2 and s2['reason'])

    # A waypoint at the robot's own place: how TARE holds a robot at an RSSI arrival, and the GBPlanner bridge after
    # it (hold_on_rf_arrival: the LiDAR position as the waypoint). The robot stands on a one-pose path.
    with sim.lock:
        x0, y0, yaw0 = sim.pose
    sim.goal = (round(x0 + OFFSET_X * math.cos(yaw0), 2), round(y0 + OFFSET_X * math.sin(yaw0), 2))
    # (A waypoint within goal_change_m, 0.3 m, of the goal just reached is the same goal for the adapter.)
    time.sleep(1.0)
    ok, dt, s = sim.wait('own place', 10.0, lambda s: s['state'] == 'REACHED' and
                         math.hypot(s['goal'][0] - sim.goal[0], s['goal'][1] - sim.goal[1]) <= 0.31)
    time.sleep(2.0)
    with sim.lock:
        last, pose = sim.paths[-1], tuple(sim.pose)
    check('waypoint at the robot itself: REACHED, one-pose path, the robot stands',
          ok and last['n'] == 1 and math.hypot(pose[0] - x0, pose[1] - y0) < 0.05, after_s=round(dt, 2),
          state=s and s['state'], reason=s and s['reason'], moved_m=round(math.hypot(pose[0] - x0, pose[1] - y0), 3),
          last_path_poses=last['n'])
    # Stop arbitration: HOLD is reported, planning goes on (the supervisor tests the path while the robot is held).
    sim.goal = (-5.5, 0.0) if a.map == 'slope' and not a.steep else (a.start[0], a.start[1])
    if a.rule and a.map == 'band':
        # the way back to the start leads round the band: a goal on the level ground ahead instead
        with sim.lock:
            sim.goal = (sim.pose[0] + 1.5, a.start[1])
    elif a.rule:
        # map cross: the start lies in the ground that was never measured under the robot (1.2 m round it); a goal
        # on the measured level ground ahead of it instead, behind the robot. Start the case with --start -6 -4 0:
        # from the default start the robot ends between that ground and the slope with no known ground to go to.
        sim.goal = (a.start[0] + 1.5, a.start[1])
    sim.stop = 2
    # (The path must be one planned for the new goal: the robot has just stood on a one-pose path for seconds.)
    ok, dt, s = sim.wait('hold', 10.0, lambda s: s['state'] == 'HOLD' and s['path_valid'] and
                         math.hypot(s['goal'][0] - sim.goal[0], s['goal'][1] - sim.goal[1]) <= 0.31 and
                         s['path_age_s'] is not None and s['path_age_s'] < 2.0)
    time.sleep(0.6)
    with sim.lock:
        fresh = [p for p in sim.paths[-3:] if p['n'] >= 2]
    check('final_stop 2: HOLD with a valid path for the new goal', ok and len(fresh) > 0, after_s=round(dt, 2),
          reason=s and s['reason'], path_age_s=s and s['path_age_s'])
    sim.stop = 0
    ok, dt, s = sim.wait('released', 5.0, lambda s: s['state'] == 'FOLLOWING')
    check('final_stop 0: FOLLOWING', ok, after_s=round(dt, 2))
    sim.goal = None
    ok, dt, s = sim.wait('idle', 6.0, lambda s: s['state'] == 'IDLE' and s['reason'] == 'goal_timeout')
    time.sleep(1.2)
    with sim.lock:
        last = sim.paths[-1]
    check('no waypoint for 2 s: IDLE, one-pose path', ok and last['n'] == 1, after_s=round(dt, 2))

    with sim.lock:
        out = dict(map=a.map, speed=a.speed, results=results, states=sim.states, final_status=sim.status,
                   passed=ok_all)
    with open(os.path.join(a.out, 'offline_%s.json' % a.map), 'w') as f:
        json.dump(out, f, indent=1)
    print('PASSED' if ok_all else 'FAILED', '%d/%d checks' % (sum(r['ok'] for r in results), len(results)))
    sys.exit(0 if ok_all else 1)


if __name__ == '__main__':
    main()
