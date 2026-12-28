#!/usr/bin/env python3
"""HERCULES simulator -> ROS 1, one node for the three robots.

Publishes  /clock                      every 5 ms step
           /robotN/imu/data            sensor_msgs/Imu, 200 Hz, frame robotN/imu_link; orientation is marked as not provided
           /robotN/velodyne_points     sensor_msgs/PointCloud2, 10 Hz, layouts and frames of our Gazebo sensors (clouds.py)
           /robot3/odometry_lidar/points  the drone's LiDAR for odometry and map registration, see below
           /gazebo/model_states        GROUND TRUTH, 200 Hz, for radio simulation and scoring only
The drone's LiDAR (~drone_down_view true): the simulator casts 70 channels, -52.4 .. 52 deg, from one point (DOWN_VIEW). Channels 30 .. 69
are exactly the 40 channels, -7 .. 52 deg, of the odometry tests; only they go to odometry_lidar/points, unchanged. All 70 go to
velodyne_points for the flight layer and the planner, turned by pi about x: those nodes expect the inverted lower LiDAR of our Gazebo drone
(frame robot3/mid360_optical) and turn it back. The lower channels stand for that second LiDAR under the body, here at the same point.
~drone_down_view false: 40 channels as in the odometry tests, on odometry_lidar/points only (the drone then cannot fly by itself).
Subscribes /robotN/cmd_vel             geometry_msgs/Twist in body axes (forward, left, up; yaw rate counter-clockwise)
Start: the robots are set down slightly above the ground. IMU and scans are published only from the moment all three TRUE poses have been still
(StillCheck, not before stamp 6 s) - a start condition of the simulator; ground truth and clock run from the beginning.
Order: for every step first the clock, then that step's IMU, ground truth, scans. All stamps are the simulator's.
Nothing may be lost: a dropped sample, a hole in the sequence or an uneven stamp ends the node with exit code 3; a simulator that goes
away ends it with 4. No noise is added here; it is an option of the simulator. Parameters: ~port (41451), ~poll_s (wall, 0.01),
~truth_file: ModelStates carries no stamp, so scoring reads this file instead: float64 rows, stamp [ns], then per robot x y z qx qy qz qw vx vy vz wx wy wz."""
import heapq
import json
import sys
import threading
import time

import numpy as np
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Point, Pose, Quaternion, Twist, Vector3
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, PointField

from hercules_bridge import clouds
from hercules_bridge.client import Client, LostData, SimulatorGone, Stream, info, status
from hercules_bridge.frames import flip, flip_quat, rotate
from hercules_bridge.still import StillCheck

STEP = 5000000
DOWN_VIEW = dict(channels=70, columns=512, elev_min_deg=-7.0 - 30 * 59.0 / 39, elev_max_deg=52.0)     # launch: run_hercules.py
UPPER = 30                                                                                          # first channel of the 40 upper ones
ROBOTS = [('robot1', 'Husky1', 'os1'), ('robot2', 'Go2', 'livox'), ('robot3', 'Drone1', 'livox_raw')]


def stamp(ns):
    return rospy.Time(ns // 1000000000, ns % 1000000000)


class Commands(threading.Thread):
    """Sends the newest command of each robot on its own connection, so a slow reply never delays the sensors."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.client, self.cv, self.new, self.sent, self.error = Client(port), threading.Condition(), {}, 0, None
        self.start()

    def put(self, vehicle, m):
        v = flip(np.array([m.linear.x, m.linear.y, m.linear.z]))
        w = flip(np.array([m.angular.x, m.angular.y, m.angular.z]))
        with self.cv:
            self.new[vehicle] = (float(v[0]), float(v[1]), float(v[2]), float(w[2]))
            self.cv.notify()

    def run(self):
        try:
            while True:
                with self.cv:
                    while not self.new:
                        self.cv.wait()
                    new, self.new = self.new, {}
                for vehicle, c in new.items():
                    if np.isfinite(c).all():
                        self.client.call('setCommand', vehicle, c[0], c[1], c[2], c[3], False)
                        self.sent += 1
        except (SimulatorGone, RuntimeError) as e:
            self.error = str(e)


class Bridge:
    def __init__(self):
        self.port = int(rospy.get_param('~port', 41451))
        self.poll = float(rospy.get_param('~poll_s', 0.01))
        self.client = Client(self.port)
        self.info = info(self.client)
        for part in ('clock', 'map', 'imu_noise', 'vehicles'):
            rospy.loginfo('simulator %s: %s', part, json.dumps(self.info.get(part)))
        self.pub_clock = rospy.Publisher('/clock', Clock, queue_size=2000)
        self.pub_truth = rospy.Publisher('/gazebo/model_states', ModelStates, queue_size=2000)
        self.commands = Commands(self.port)
        now = self.client.call('getLockstepTime')
        lidar = self.lidars()
        self.robots, self.pattern_checked = [], {}
        for name, vehicle, kind in ROBOTS:
            r = dict(name=name, vehicle=vehicle, kind=kind,
                     imu=Stream(self.client, 'getImuSince', vehicle, now, STEP), pose=Stream(self.client, 'getPoseSince', vehicle, now, STEP),
                     scan=Stream(self.client, 'getLidarSince', vehicle, now, lidar[vehicle]['period_ns']),
                     pattern=clouds.Pattern(lidar[vehicle]['channels'], lidar[vehicle]['columns'], lidar[vehicle]['elev_min_deg'],
                                            lidar[vehicle]['elev_max_deg'], lidar[vehicle]['range_m']),
                     pub_imu=rospy.Publisher('/%s/imu/data' % name, Imu, queue_size=2000),
                     pub_scan=rospy.Publisher('/%s/velodyne_points' % name, PointCloud2, queue_size=20),
                     fields=[PointField(n, o, t, 1) for n, o, t in clouds.LAYOUT[kind][1]], step=clouds.LAYOUT[kind][0].itemsize)
            r['frame'] = name + ('/mid360_optical' if kind == 'livox_raw' else '/velodyne')
            if kind == 'livox_raw':
                r['pub_odometry'] = rospy.Publisher('/%s/odometry_lidar/points' % name, PointCloud2, queue_size=20)
                r['upper'] = r['pattern']
                r['down'] = bool(rospy.get_param('~drone_down_view', False))
                if r['down']:
                    have, want = lidar[vehicle], DOWN_VIEW
                    if any(abs(have[k] - want[k]) > 1e-3 for k in want):
                        raise LostData('the drone LiDAR of the simulator is %s, needed %s' % (have, want))
                    r['upper'] = clouds.Pattern(40, 512, -7.0, 52.0, lidar[vehicle]['range_m'])
                r['near'] = 0
            rospy.Subscriber('/%s/cmd_vel' % name, Twist, lambda m, v=vehicle: self.commands.put(v, m), queue_size=1, tcp_nodelay=True)
            self.robots.append(r)
        path = rospy.get_param('~truth_file', '')
        self.truth_file = open(path, 'wb') if path else None
        self.heap, self.n, self.clock_ns, self.height = [], 0, now, {r['name']: 0.0 for r in self.robots}
        self.still, self.open = StillCheck(len(self.robots)), False
        self.stats = dict(t0=time.time(), s0=now, last=time.time(), last_s=now, busy=0.0, lag=0.0)

    def lidars(self):
        """LiDAR pattern of each vehicle as the simulator reports it"""
        out = {}
        for name, v in self.info['vehicles'].items():
            l = v['lidar']
            out[name] = dict(channels=l['channels'], columns=l['columns'], elev_min_deg=l['elev_min_deg'], elev_max_deg=l['elev_max_deg'],
                                  range_m=l['range_m'], period_ns=int(round(1e9 / l['rate_hz'])))
        return out

    def push(self, t, order, kind, payload):
        self.n += 1
        heapq.heappush(self.heap, (t, order, self.n, kind, payload))

    def read(self):
        """Everything new from all streams; returns the time up to which every stream is complete"""
        horizon = None
        for i, r in enumerate(self.robots):
            now, t, d = r['imu'].samples(6)
            if horizon is None:           # how far the simulator is ahead of what the stack has been given, in simulated time
                self.stats['lag'] = max(self.stats['lag'], (now - self.clock_ns) * 1e-9)
            horizon = now if horizon is None else min(horizon, now)
            g, f = flip(d[:, 0:3]), flip(d[:, 3:6])
            for k in range(len(t)):
                self.push(int(t[k]), 1, 'imu', (r, g[k], f[k]))
            now, t, d = r['pose'].samples(13)
            horizon = min(horizon, now)
            p, q, v, w = flip(d[:, 0:3]), flip_quat(d[:, 3:7]), flip(d[:, 7:10]), flip(d[:, 10:13])
            for k in range(len(t)):
                self.push(int(t[k]), 2, 'pose', (i, p[k], q[k], v[k], rotate(q[k], w[k])))
            now, scans = r['scan'].scans()
            horizon = min(horizon, now)
            for t, xyz, ch, col in scans:
                self.push(t, 3, 'scan', (r, xyz, ch, col))
        return horizon

    def release(self, horizon):
        """Publish in time order up to the horizon, the clock first in every step"""
        truth = {}
        while self.clock_ns + STEP <= horizon:
            self.clock_ns += STEP
            now = stamp(self.clock_ns)
            self.pub_clock.publish(Clock(now))
            while self.heap and self.heap[0][0] <= self.clock_ns:
                t, _, _, kind, p = heapq.heappop(self.heap)
                if t != self.clock_ns:
                    raise LostData('%s stamp %d is not on the clock step %d' % (kind, t, self.clock_ns))
                if kind != 'pose' and not self.open:
                    continue
                if kind == 'imu':
                    m = Imu()
                    m.header.stamp, m.header.frame_id = now, p[0]['name'] + '/imu_link'
                    m.angular_velocity, m.linear_acceleration = Vector3(*p[1]), Vector3(*p[2])
                    m.orientation.w, m.orientation_covariance[0] = 1.0, -1.0         # no orientation: it would be ground truth
                    p[0]['pub_imu'].publish(m)
                elif kind == 'pose':
                    truth[p[0]] = p[1:]
                    if len(truth) == len(self.robots):
                        self.truth(truth)
                        if not self.open and self.still.add(self.clock_ns, [truth[i] for i in range(len(self.robots))]):
                            self.open = True                                 # sensors from the next step on
                            rospy.loginfo('all robots still at %.3f s: sensors open', self.clock_ns * 1e-9)
                        truth = {}
                else:
                    self.scan(now, *p)

    def truth(self, truth):
        m = ModelStates()
        for i, r in enumerate(self.robots):
            p, q, v, w = truth[i]
            self.height[r['name']] = p[2]             # only for the count of near points in scan()
            m.name.append(r['name'])
            m.pose.append(Pose(Point(*p), Quaternion(q[1], q[2], q[3], q[0])))
            m.twist.append(Twist(Vector3(*v), Vector3(*w)))
        self.pub_truth.publish(m)
        if self.truth_file:
            row = [float(self.clock_ns)]
            for i in range(len(self.robots)):
                p, q, v, w = truth[i]
                row += [*p, q[1], q[2], q[3], q[0], *v, *w]
            self.truth_file.write(np.array(row, dtype='<f8').tobytes())

    def scan(self, now, r, xyz, channel, column):
        if r['name'] not in self.pattern_checked and len(xyz):
            e = r['pattern'].error(flip(xyz), channel, column)
            rospy.loginfo('%s: ray pattern agrees with the simulator within %.1e', r['name'], e)
            if e > 1e-3:
                raise LostData('%s: ray directions differ from the announced pattern by %.4f' % (r['name'], e))
            self.pattern_checked[r['name']] = e
        if r['kind'] != 'livox_raw':
            r['pub_scan'].publish(self.cloud(now, r, *clouds.build(r['kind'], xyz, channel, column, r['pattern'])))
            return
        xyz_up, channel_up, column_up = clouds.upper(xyz, channel, column, UPPER) if r['down'] else (xyz, channel, column)
        r['pub_odometry'].publish(self.cloud(now, r, *clouds.build('livox_raw', xyz_up, channel_up, column_up, r['upper'])))
        if r['down']:
            if self.height[r['name']] > 1.2:          # in the air: the ground is farther than 0.75 m below the LiDAR
                r['near'] += int((np.linalg.norm(xyz, axis=1) < 0.75).sum())    # the drone must not see itself (the simulator leaves its body out)
            r['pub_scan'].publish(self.cloud(now, r, *clouds.build('livox_raw', xyz, channel, column, r['pattern'], inverted=True)))

    @staticmethod
    def cloud(now, r, data, width, dense):
        m = PointCloud2()
        m.header.stamp, m.header.frame_id = now, r['frame']
        m.data, m.width, m.is_dense = data, width, dense
        m.height, m.fields, m.is_bigendian, m.point_step, m.row_step = 1, r['fields'], False, r['step'], r['step'] * width
        return m

    def report(self):
        s, w = self.stats, time.time()
        if w - s['last'] < 10.0:
            return
        sim = (self.clock_ns - s['last_s']) * 1e-9
        rospy.loginfo('bridge: sim %.1f s, real-time factor %.3f (whole run %.3f), bridge busy %.0f %%, commands sent %d, samples %s', self.clock_ns * 1e-9,
                      sim / (w - s['last']), (self.clock_ns - s['s0']) * 1e-9 / (w - s['t0']), 100 * s['busy'] / (w - s['last']), self.commands.sent,
                      [(r['imu'].count, r['pose'].count, r['scan'].count) for r in self.robots])
        rospy.loginfo('bridge: drone LiDAR points nearer than 0.75 m in the air so far: %d', sum(r.get('near', 0) for r in self.robots))
        rospy.loginfo('bridge: largest delay behind the simulator %.3f s simulated', s['lag'])
        s.update(last=w, last_s=self.clock_ns, busy=0.0, lag=0.0)

    def run(self):
        while not rospy.is_shutdown():
            t = time.time()
            self.release(self.read())
            if self.commands.error:
                raise SimulatorGone('commands: ' + self.commands.error)
            d = time.time() - t
            self.stats['busy'] += d
            self.report()
            if d < self.poll:
                time.sleep(self.poll - d)


if __name__ == '__main__':
    rospy.init_node('hercules_bridge', disable_rostime=True)
    code, bridge = 0, None
    try:
        bridge = Bridge()
        bridge.run()
    except LostData as e:
        rospy.logfatal('DATA LOST: %s', e)
        code = 3
    except SimulatorGone as e:
        if not rospy.is_shutdown():
            rospy.logfatal('SIMULATOR GONE: %s', e)
            code = 4
    finally:
        if bridge and bridge.truth_file:
            bridge.truth_file.close()
    rospy.signal_shutdown('done')
    sys.exit(code)
