#!/usr/bin/env python3
"""The built flight node with SKID_DRONE_NEARBY_GROUND above a made van, no simulator. The drone follows its set-points exactly once a flight has begun;
before that the test carries it. Starts its own roscore.  python3 nearby_ground_node_test.py   (built workspace sourced; about three minutes)

  hang   carried from the road to 0.7 m above the roof, 1.0 m below its lower limit there: climbs by itself, asked for by time, without any goal, to 0.25 m
         inside its range; then a goal behind the van is flown, down to 3.0 m above the road, and nothing is asked for any more
  high   carried to 5.6 m above the road: comes down by itself to 0.25 m below its upper limit
  held   0.7 m above the roof with the external stop on: nothing is asked for; released: it climbs
  wall   0.7 m above the roof with a pole in its body volume: no climb is asked for
  off    the switch off: nothing is asked for, and the status names no range"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np

PORT = int(os.environ.get('TEST_PORT', 11764))
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d' % PORT, ROS_IP='127.0.0.1')
FREE, OCCUPIED, AGL_INVALID = 1, 2, 3                # QueryState.srv
MIN_AGL, MAX_AGL, ROOF = 1.7, 5.0, 2.8
VAN = (np.array([0., -1., 0.]), np.array([5.5, 1., ROOF]))
POLE = (np.array([2.5, -.05, ROOF]), np.array([2.6, .05, 6.]))
HALL = (np.array([-7., -5., 0.]), np.array([13., 5., 7.2]))
MOUNT = np.array([1., -1., -1.])                     # mid360_mount.h: the sensor hangs upside down, turned about x


def rays(n=16000):
    """evenly over the sphere, without the cones above and below that the sensor does not see (52 deg)"""
    k = np.arange(n) + .5
    z, a = np.sin(np.radians(52)) * (1 - 2 * k / n), np.pi * (1 + 5 ** .5) * k
    r = np.sqrt(1 - z * z)
    return np.stack([r * np.cos(a), r * np.sin(a), z], -1)


RAYS = rays()


def scan(origin, objects):
    """hits on the hall's floor, walls and ceiling and on the objects (boxes), 1 cm of noise"""
    with np.errstate(divide='ignore', invalid='ignore'):
        far = np.nanmin(np.where(RAYS > 0, (HALL[1] - origin) / RAYS, np.where(RAYS < 0, (HALL[0] - origin) / RAYS, np.inf)), 1)
        for low, high in objects:
            a, b = (low - origin) / RAYS, (high - origin) / RAYS
            enter, leave = np.max(np.fmin(a, b), 1), np.min(np.fmax(a, b), 1)
            far = np.where((enter <= leave) & (enter > 0), np.fmin(far, enter), far)
    return RAYS * (far + np.random.default_rng(int(1e3 * abs(origin).sum())).normal(0, .01, len(far)))[:, None]


class Bench:
    def __init__(self, on):
        import rospy
        from geometry_msgs.msg import Point, PointStamped, Quaternion
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import PointCloud2, PointField
        from skid_aerial_navigation.msg import AerialStatus, PlanningScanOrigin
        from std_msgs.msg import Header, Int8, String
        from trajectory_msgs.msg import MultiDOFJointTrajectory
        self.rospy = rospy
        self.msg = dict(Point=Point, PointStamped=PointStamped, Quaternion=Quaternion, Odometry=Odometry, Clock=Clock, PointCloud2=PointCloud2,
                        PointField=PointField, Header=Header, Int8=Int8)
        ns = '/n%d_%s' % (int(time.time() * 10) % 100000, 'on' if on else 'off')
        self.frame, self.t, self.body = ns[1:] + '/map', 100., np.array([-5.2, 0., 2.5])
        self.objects, self.held, self.flying, self.events, self.status = [VAN], False, False, [], None
        self.done, self.sent, self.integrated = threading.Condition(), None, 0.
        pub = lambda name, kind, latch=False: rospy.Publisher(name, kind, queue_size=20, latch=latch)
        self.clock, self.odom, self.cloud = pub('/clock', Clock), pub(ns + '/state_estimation', Odometry), pub(ns + '/velodyne_points', PointCloud2)
        self.origin, self.stop, self.way = pub(ns + '/aerial/origin', Header, True), pub(ns + '/final_stop', Int8), pub(ns + '/way_point', PointStamped)
        self.subscribers = [
            rospy.Subscriber(ns + '/aerial/events', String, self.on_event, queue_size=500),
            rospy.Subscriber(ns + '/aerial/status', AerialStatus, lambda m: setattr(self, 'status', m), queue_size=5),
            rospy.Subscriber(ns + '/aerial/planning_scan_origin', PlanningScanOrigin, self.on_scan, queue_size=5),
            rospy.Subscriber(ns + '/aerial/setpoint', MultiDOFJointTrajectory, self.on_setpoint, queue_size=5)]
        node = ns + '/aerial_navigation'
        # config/aerial.yaml with what town and city change
        for k, v in dict(map_frame=self.frame, use_upper_lidar=False, sensor_to_body_z=-.15, body_radius=.7, min_agl=MIN_AGL, max_agl=MAX_AGL,
                         allow_unknown_ground=True, allow_unknown_ground_vertical_motion=True, stationary_body_free_override=True,
                         stationary_body_anchor_max_distance=.23, stationary_body_anchor_recent_free=True, flight_mode='continuous').items():
            rospy.set_param(node + '/' + k, v)
        for k, v in dict(resolution_astar=.4, lambda_heu=1., max_search_time=.15, allocate_num=40000).items():
            rospy.set_param(node + '/astar/' + k, v)
        if on:
            rospy.set_param(node + '/nearby_ground', True)
        self.log = tempfile.NamedTemporaryFile('w+', suffix='.txt')
        self.node = subprocess.Popen(['rosrun', 'skid_aerial_navigation', 'aerial_navigation_node', '__name:=aerial_navigation', '__ns:=' + ns],
                                     stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        while self.cloud.get_num_connections() < 1 or self.odom.get_num_connections() < 1:
            assert self.node.poll() is None, open(self.log.name).read()[-2000:]
            time.sleep(.1)
        time.sleep(.5)
        self.go(4., along=[-4., 0., 3.])              # a drone that has never moved has not seen the space straight above and below it
        self.go(1.)
        self.fly([-2.6, 0., 3.])                      # its first goal: until one has come the drone may still be taking off

    def on_event(self, m):
        e = json.loads(m.data)
        self.events.append(e)
        self.flying |= e['event'] == 'trajectory_activated'

    def on_scan(self, m):
        with self.done:
            self.integrated = m.header.stamp.to_sec()
            self.done.notify_all()

    def on_setpoint(self, m):
        if self.flying:
            p = m.points[0].transforms[0].translation
            self.body = np.array([p.x, p.y, p.z])

    def go(self, seconds, along=None):
        """time goes on; along: the test carries the drone to this place meanwhile"""
        rospy, k = self.rospy, self.msg
        n, start = int(round(seconds * 50)), self.body.copy()
        for step in range(n):
            self.t += .02
            i, now = int(round(self.t * 50)), rospy.Time.from_sec(round(self.t, 3))
            if along is not None:
                self.flying, self.body = False, start + (np.array(along) - start) * (step + 1) / n
            self.clock.publish(k['Clock'](now))
            if self.t < 100.1:
                self.origin.publish(k['Header'](seq=1, stamp=now, frame_id=self.frame))
            if i % 25 == 0:
                self.stop.publish(k['Int8'](1 if self.held else 0))
            if i % 10 == 0:
                with self.done:                       # the scan before must be in the map, however slow the machine is
                    assert self.sent is None or self.done.wait_for(lambda: self.integrated >= self.sent - 1e-3, 20), 'scan of %.2f s not integrated' % self.sent
                self.sent = round(self.t, 3) if self.t > 100.2 else None
            if i % 5 == 0:
                self.sense(now, i % 10 == 0)
            time.sleep(.004)

    def sense(self, now, with_scan):
        """odometry ten times, a scan five times a second"""
        k, sensor = self.msg, self.body + [0, 0, .15]
        m = k['Odometry']()
        m.header.stamp, m.header.frame_id = now, self.frame
        m.pose.pose.position, m.pose.pose.orientation = k['Point'](*sensor), k['Quaternion'](0, 0, 0, 1)
        self.odom.publish(m)
        if not with_scan:
            return
        q = scan(sensor, self.objects) * MOUNT       # map axes -> the sensor's own
        a = np.zeros(len(q), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('beam_status', 'u1')])
        a['x'], a['y'], a['z'], a['beam_status'] = q[:, 0], q[:, 1], q[:, 2], 1
        c = k['PointCloud2'](height=1, width=len(q), point_step=13, row_step=13 * len(q), is_dense=True, data=a.tobytes())
        c.header.stamp, c.header.frame_id = now, self.frame.split('/')[0] + '/mid360_optical'
        F = k['PointField']
        c.fields = [F('x', 0, F.FLOAT32, 1), F('y', 4, F.FLOAT32, 1), F('z', 8, F.FLOAT32, 1), F('beam_status', 12, F.UINT8, 1)]
        self.cloud.publish(c)

    def fly(self, goal, longest=60.):
        """a goal, repeated like the bridge does, until the drone has arrived there"""
        m, before, end = self.msg['PointStamped'](), len(self.named('arrival')), self.t + longest
        m.header.frame_id, m.point = self.frame, self.msg['Point'](*goal)
        while len(self.named('arrival')) == before and self.t < end:
            m.header.stamp = self.rospy.Time.from_sec(round(self.t, 3))
            self.way.publish(m)
            self.go(.2)
        assert len(self.named('arrival')) > before, (goal, self.body, self.events[-4:])
        self.go(.5)

    def until(self, event, longest):
        end = self.t + longest
        while not self.named(event) and self.t < end:
            self.go(.1)
        return self.named(event)

    def named(self, *names):
        return [(e['stamp'], e['event'], e['reason']) for e in self.events if e['event'] in names]

    def end(self):
        os.killpg(self.node.pid, signal.SIGINT)
        self.node.wait(10)


def check(ok, what, more=''):
    print(('ok   ' if ok else 'FAIL ') + what, '' if ok else more, flush=True)
    return bool(ok)


ASKED = ('below_band_climb_attempt', 'below_band_climb_refused', 'below_band_climb_started', 'above_band_descent_attempt',
         'above_band_descent_refused', 'above_band_descent_started')
ABOVE = [2., 0., ROOF + .7]                           # above the van, 1.0 m below its lower limit there


def main():
    import rospy
    core = subprocess.Popen(['roscore', '-p', str(PORT)], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
    good = True
    try:
        time.sleep(3)
        subprocess.check_call(['rosparam', 'set', '/use_sim_time', 'true'])
        rospy.init_node('nearby_ground_test', disable_signals=True)

        b = Bench(True)
        good &= check(not b.named(*ASKED) and b.status.nearby_ground and b.status.range_known and not b.status.over_top and
                      abs(b.status.lowest_body_height - MIN_AGL) < .06 and abs(b.status.highest_body_height - MAX_AGL) < .06,
                      'road: the range counts from the road, nothing is asked for', b.status)
        b.go(9, along=ABOVE)
        rest = b.t
        started = b.until('below_band_climb_started', 8.)
        good &= check(started and started[0][0] - rest < 5. and not b.named('goal_rejected'), 'hang: the climb is asked for by time, no goal was needed', (rest, b.events[-6:]))
        done = b.until('below_band_climb_done', 12.)
        b.go(1)
        good &= check(done and abs(b.body[2] - (ROOF + MIN_AGL + .25)) < .08 and np.hypot(*(b.body[:2] - ABOVE[:2])) < .01, 'hang: straight up, to 0.25 m inside the range', (b.body, b.events[-6:]))
        good &= check(b.status.over_top and b.status.body_state == FREE and abs(b.status.range_ground) < .06 and
                      abs(b.status.lowest_body_height - ROOF - MIN_AGL) < .08 and abs(b.status.highest_body_height - MAX_AGL) < .06,
                      'hang: the upper limit counts from the road, the lower one from the roof', b.status)
        asked = len(b.named(*ASKED))
        b.fly([9.5, 0., 3.])
        good &= check(abs(b.body[2] - 3.) < .05 and b.status.body_state == FREE and not b.status.over_top and len(b.named(*ASKED)) == asked,
                      'hang: behind the van down to 3.0 m above the road, and nothing is asked for any more', (b.body, b.events[-6:]))

        b.go(9, along=[9.5, 0., 5.6])
        b.until('above_band_descent_done', 20.)
        b.go(1)
        good &= check(b.named('above_band_descent_done') and abs(b.body[2] - (MAX_AGL - .25)) < .08, 'high: down by itself to 0.25 m below the upper limit', (b.body, b.events[-6:]))
        b.end()

        b = Bench(True)
        b.held = True
        b.go(9, along=ABOVE)
        b.go(6)
        good &= check(not b.named(*ASKED) and b.status.body_state == AGL_INVALID and b.status.body_volume_state == FREE,
                      'held: nothing is asked for; the status says that only the height is wrong', (b.status, b.events[-4:]))
        b.held = False
        good &= check(b.until('below_band_climb_started', 5.), 'released: it climbs', b.events[-6:])
        b.end()

        b = Bench(True)
        b.go(9, along=ABOVE)
        b.objects.append(POLE)
        n = len(b.named(*ASKED))
        b.go(6)
        good &= check(len(b.named(*ASKED)) <= n + 1 and not b.named('below_band_climb_started') and b.status.body_volume_state != FREE,
                      'wall: with a pole in the body volume no climb is asked for', (b.status, b.named(*ASKED)[n:]))
        b.end()

        b = Bench(False)
        b.go(9, along=ABOVE)
        b.go(8)
        good &= check(not b.named(*ASKED, 'nearby_ground_on') and b.status.body_state == AGL_INVALID and not b.status.nearby_ground and not b.status.range_known,
                      'off: nothing is asked for, as before', (b.status, b.events[-4:]))
        b.end()
    finally:
        os.killpg(core.pid, signal.SIGINT)
    print('PASS' if good else 'FAILED')
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())
