#!/usr/bin/env python3
"""The built flight node with SKID_AERIAL_ESCAPE_BY_TIME, no simulator: a drone that follows its set-points exactly hovers in an empty room; a pole
appears inside its body volume. Starts its own roscore.  python3 escape_by_time_node_test.py   (built workspace sourced; about two minutes)

  start  before the first goal, a pole 0.20 m inside: nothing is tried or said (the ground lies in the body volume of a drone that starts on it)
  deep   0.20 m inside, more than the 0.15 m the escape may start from: refused once per second, stuck after 10 s; the pole goes: free after 1 s
  rim    0.14 m inside: it leaves by itself, without any goal, and is not stuck
  shut   0.14 m inside, and a second pole appears on the way out while it flies: it stops and holds where it is
  held   0.20 m inside with the external stop on, then with the radio hold on: nothing is tried
  off    the switch off: nothing is tried"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np

PORT = int(os.environ.get('TEST_PORT', 11763))
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d' % PORT, ROS_IP='127.0.0.1')
R = .7
POLE = np.array([.7, .1])      # in the voxel x 0.6-0.8, y 0-0.2
BEHIND = np.array([-.7, .1])   # on the other side, where the way out leads
MOUNT = np.array([1., -1., -1.])   # mid360_mount.h: the sensor hangs upside down, turned about x


def rays():
    n = 9000
    k = np.arange(n) + .5
    z, a = 1 - 2 * k / n, np.pi * (1 + 5 ** .5) * k
    r = np.sqrt(1 - z * z)
    return np.stack([r * np.cos(a), r * np.sin(a), z], -1)


def scan(origin, poles):
    """hits on the walls, the floor and the poles, 4 cm x 4 cm each"""
    d = rays()
    lo, hi = np.array([-6., -6., 0.]), np.array([6., 6., 5.])
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.nanmin(np.where(d > 0, (hi - origin) / d, np.where(d < 0, (lo - origin) / d, np.inf)), 1)
        for pole in poles:
            near, far = np.zeros(len(d)), np.full(len(d), np.inf)
            for i in range(2):
                a, b = (pole[i] - .02 - origin[i]) / d[:, i], (pole[i] + .02 - origin[i]) / d[:, i]
                near, far = np.fmax(near, np.fmin(a, b)), np.fmin(far, np.fmax(a, b))
            t = np.where((near <= far) & (near > 0), np.minimum(t, near), t)
            extra = np.array([[pole[0] - .02 * np.sign(pole[0]), pole[1], h] for h in np.arange(1.0, 3.0, .04)]) - origin   # a thin pole is not missed between two rays
            t, d = np.r_[t, np.linalg.norm(extra, axis=1)], np.vstack([d, extra / np.linalg.norm(extra, axis=1)[:, None]])
    return d * t[:, None]


class Bench:
    def __init__(self, on, x, fly=True):
        import rospy
        from geometry_msgs.msg import Point, PointStamped, Quaternion
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import PointCloud2, PointField
        from std_msgs.msg import Bool, Header, Int8, String
        from trajectory_msgs.msg import MultiDOFJointTrajectory
        self.rospy, self.on = rospy, on
        ns = '/t%d_%s' % (int(time.time() * 10) % 100000, 'on' if on else 'off')
        self.body, self.pole, self.shut, self.held, self.radio, self.t, self.events, self.said = np.array([x - 1. * fly, .1, 2.]), False, False, False, False, 100., [], []
        self.frame, self.lock = ns[1:] + '/map', threading.Lock()
        self.msg = dict(Point=Point, Quaternion=Quaternion, Odometry=Odometry, Clock=Clock, PointCloud2=PointCloud2, PointField=PointField, Header=Header, Bool=Bool, Int8=Int8)
        pub = lambda name, kind, latch=False: rospy.Publisher(name, kind, queue_size=20, latch=latch)
        self.clock, self.odom, self.cloud = pub('/clock', Clock), pub(ns + '/state_estimation', Odometry), pub(ns + '/velodyne_points', PointCloud2)
        self.origin, self.stop, self.hold = pub(ns + '/aerial/origin', Header, True), pub(ns + '/final_stop', Int8), pub(ns + '/rf_arrival_hold', Bool)
        rospy.Subscriber(ns + '/aerial/events', String, lambda m: self.events.append(json.loads(m.data)), queue_size=500)
        rospy.Subscriber(ns + '/aerial/stuck', Bool, lambda m: self.said.append(m.data), queue_size=50)
        rospy.Subscriber(ns + '/aerial/setpoint', MultiDOFJointTrajectory, self.follow, queue_size=5)
        node = ns + '/aerial_navigation'
        for k, v in dict(map_frame=self.frame, use_upper_lidar=False, sensor_to_body_z=-.15, body_radius=R, min_agl=.8, max_agl=5., allow_unknown_ground=True,
                         stationary_body_free_override=True, stationary_body_anchor_max_distance=.23, stationary_body_anchor_recent_free=True,
                         rim_escape_enabled=True, rim_escape_maximum_depth=.15, flight_mode='continuous').items():
            rospy.set_param(node + '/' + k, v)
        for k, v in dict(resolution_astar=.4, lambda_heu=1., max_search_time=.15, allocate_num=40000).items():
            rospy.set_param(node + '/astar/' + k, v)
        if on:
            rospy.set_param(node + '/escape_by_time_enabled', True)
        self.node = subprocess.Popen(['rosrun', 'skid_aerial_navigation', 'aerial_navigation_node', '__name:=aerial_navigation', '__ns:=' + ns],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(1.5)
        self.go(5.)
        if fly:                                           # the first goal: from 1 m beside
            goal, way = PointStamped(), rospy.Publisher(ns + '/way_point', PointStamped, queue_size=2)
            goal.header.frame_id, goal.point = self.frame, Point(x, .1, 2.)
            while not self.named('arrival') and self.t < 130.:
                goal.header.stamp = rospy.Time.from_sec(round(self.t, 3))
                way.publish(goal)
                self.go(.5)
            self.go(1.)
            assert self.named('arrival') and np.hypot(*(self.body[:2] - [x, .1])) < .03, (self.body, self.events[-5:])

    def follow(self, m):
        p = m.points[0].transforms[0].translation
        if m.header.stamp.to_sec() > 102:
            self.body = np.array([p.x, p.y, p.z])

    def go(self, seconds):
        rospy, k = self.rospy, self.msg
        for _ in range(int(round(seconds * 50))):
            self.t += .02
            i = int(round(self.t * 50))
            now = rospy.Time.from_sec(round(self.t, 3))
            self.clock.publish(k['Clock'](now))
            if i % 25 == 0:
                self.stop.publish(k['Int8'](1 if self.held else 0))
                if self.radio:
                    self.hold.publish(k['Bool'](True))
            if self.t < 100.1:
                self.origin.publish(k['Header'](seq=1, stamp=now, frame_id=self.frame))
            if i % 5 == 0:
                sensor = self.body + [0, 0, .15]
                m = k['Odometry']()
                m.header.stamp, m.header.frame_id = now, self.frame
                m.pose.pose.position, m.pose.pose.orientation = k['Point'](*sensor), k['Quaternion'](0, 0, 0, 1)
                self.odom.publish(m)
                q = scan(sensor, [POLE] * self.pole + [BEHIND] * self.shut) * MOUNT      # map axes -> the sensor's own
                a = np.zeros(len(q), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('beam_status', 'u1')])
                a['x'], a['y'], a['z'], a['beam_status'] = q[:, 0], q[:, 1], q[:, 2], 1
                c = k['PointCloud2'](height=1, width=len(q), point_step=13, row_step=13 * len(q), is_dense=True, data=a.tobytes())
                c.header.stamp, c.header.frame_id = now, self.frame.split('/')[0] + '/mid360_optical'
                F = k['PointField']
                c.fields = [F('x', 0, F.FLOAT32, 1), F('y', 4, F.FLOAT32, 1), F('z', 8, F.FLOAT32, 1), F('beam_status', 12, F.UINT8, 1)]
                self.cloud.publish(c)
            time.sleep(.005)

    def named(self, *names):
        return [(e['stamp'], e['event'], e['reason']) for e in self.events if e['event'] in names]

    def end(self):
        os.killpg(self.node.pid, signal.SIGINT)
        self.node.wait(10)


def check(ok, what, more=''):
    print(('ok   ' if ok else 'FAIL ') + what, '' if ok else more, flush=True)
    return bool(ok)


def main():
    import rospy
    core = subprocess.Popen(['roscore', '-p', str(PORT)], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
    good = True
    try:
        time.sleep(3)
        subprocess.check_call(['rosparam', 'set', '/use_sim_time', 'true'])
        rospy.init_node('escape_by_time_test', disable_signals=True)
        tried = ('rim_escape_refused', 'rim_escape_attempt', 'rim_escape_started', 'stuck')

        b = Bench(True, .1, fly=False)
        b.pole = True
        b.go(20)
        good &= check(not b.named(*tried) and b.said == [False], 'start: nothing is tried or said before the first goal', (b.events[-5:], b.said))
        b.end()

        b = Bench(True, .1)
        good &= check(not b.named(*tried) and b.said == [False], 'free: nothing is tried, and "not stuck" is said', (b.events[-5:], b.said))
        b.pole, t0 = True, b.t
        b.go(25)
        refused, stuck = b.named('rim_escape_refused'), b.named('stuck')
        good &= check(refused and refused[0][0] - t0 < 1.3, 'deep: the first attempt comes at once', (t0, b.events[-5:]))
        gaps = np.diff([r[0] for r in refused])
        # the lines are stamped when they are written, some 0.05 s after the tick: the clock itself is held over the whole time
        good &= check(len(refused) >= 20 and gaps.mean() > .99 and gaps.min() > .85 and gaps.max() < 1.25, 'deep: one attempt per second', gaps)
        # the very first attempt may still see the planning map of the second before
        good &= check(all(r[2].startswith('blocked_voxel_too_deep') for r in refused[1:]) and not b.named('rim_escape_started'), 'deep: refused every time', refused[:2])
        good &= check(len(stuck) == 1 and 9.9 < stuck[0][0] - refused[0][0] < 10.4 and 'depth=0.2' in stuck[0][2] and b.said[-1] is True, 'deep: stuck once, after 10 s', (stuck, b.said))
        b.pole, t1 = False, b.t
        b.go(8)
        done = b.named('stuck_end')
        good &= check(len(done) == 1 and 1. <= done[0][0] - t1 < 6 and b.said[-1] is False, 'the pole goes: not stuck any more', (t1, done, b.said))
        b.end()

        b = Bench(True, .04)
        b.pole, t0 = True, b.t
        b.go(16)
        start, done = b.named('rim_escape_started'), b.named('rim_escape_done')
        good &= check(start and start[0][0] - t0 < 1.5 and not b.named('goal_rejected'), 'rim: it leaves by itself, no goal was refused', b.events[-6:])
        good &= check(done and not b.named('stuck') and np.hypot(*(np.maximum(np.abs(b.body[:2] - [.7, .1]) - .1, 0))) > R, 'rim: it ends free and was never stuck', (b.body, b.events[-6:]))
        b.end()

        b = Bench(True, .04)
        b.pole = True
        while not b.named('rim_escape_started') and b.t < 140:
            b.go(.1)
        b.shut = True
        b.go(4)
        told = [(round(t, 2), n, r[:60]) for t, n, r in b.named('rim_escape_started', 'replan_required', 'rim_escape_done', 'rim_escape_refused')]
        starts, ended = b.named('rim_escape_started'), [e for e in b.named('replan_required') if e[2].startswith('map_changed')]
        good &= check(starts and ended and not [e for e in b.named('rim_escape_done') if e[0] < ended[0][0]], 'shut: the flight ends when its way is blocked', told)
        # what follows is a new attempt with its own check, not before a second is over, and not toward either pole
        # .85, not 1: the node waits a second from the start of an attempt, the event is stamped when the way out is planned, so a slow plan and a quick one look closer (as in 'deep')
        gaps = [np.hypot(*np.maximum(np.abs(b.body[:2] - q) - .1, 0)) for q in (POLE, BEHIND)]
        good &= check(starts[-1][0] - starts[0][0] > .85 or len(starts) == 1, 'shut: a new attempt only after its time', told)
        good &= check(min(gaps) > R - .2, 'shut: it did not fly into the second pole', (b.body, gaps))
        b.end()

        b = Bench(True, .1)
        b.held = True
        b.go(1)
        b.pole = True
        b.go(15)
        good &= check(not b.named(*tried), 'external stop: nothing is tried', b.events[-5:])
        b.radio, b.held = True, False
        b.go(1)
        n = len(b.named(*tried))
        b.go(15)
        good &= check(len(b.named(*tried)) == n and not b.named('stuck'), 'radio hold: nothing is tried', b.events[-5:])
        b.end()

        b = Bench(False, .1)
        b.pole = True
        b.go(20)
        good &= check(not b.named(*tried, 'escape_by_time_on') and not b.said, 'switch off: nothing is tried or said', b.events[-5:])
        b.end()
    finally:
        os.killpg(core.pid, signal.SIGINT)
    print('PASS' if good else 'FAILED')
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())
