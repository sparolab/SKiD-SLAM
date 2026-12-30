#!/usr/bin/env python3
"""The flight tracker's velocity commands -> /<robot>/cmd_vel of the simulator, and the take-off.

On the campus the drone starts in the air and an actuator plugin follows /<robot>/aerial/body_command. Here it stands on the ground, and
the flight layer plans only from a body volume it has seen free, at least SKID_DRONE_MIN_AGL above ground. So this node climbs once, straight up, as
soon as the drone's own odometry has run for a moment, and then passes the tracker's commands on. Input is the drone's own odometry
(state_estimation), never ground truth.

  ground   no command (the motors start at the first one), so the start check of the odometry sees a still robot
  climb    from ~settle_s after the first odometry: up, at most 0.5 m/s, until the odometry says ~climb_m
  hold     zero velocity (the simulator then keeps the place) until the tracker is TRACKING a setpoint of the flight layer that lies at the
           drone's own height (~near_m): before its first goal the flight layer holds the place where it first saw the drone, on the
           ground, and the tracker would fly down to it
  fly      the tracker's velocity and yaw rate; zero when they are older than 0.3 s
Odometry older than 0.6 s: zero velocity in every phase (the tracker's own limit).

SKID_AERIAL_EARLY_BRAKING=on (default off, this simulator only): the simulated drone answers a velocity command about 0.7 s late, so it runs past the end
of every path. In the phase fly the command becomes v + 0.7 s x a, v and a being the tracker's velocity and the acceleration of the path, which Gazebo's
actuator uses too; then the tracker's limits again, 0.6 m/s and 0.8 m/s2, all in the map's axes. The flight layer sends a = 0 whenever no path is flown,
and a counts only while the tracker is TRACKING. Zero for old data is sent at once, with and without the switch."""
import json
import math

GROUND, CLIMB, HOLD, FLY = 'ground', 'climb', 'hold', 'fly'
LAG_S = 0.7                               # fitted to recorded flights: the drone's velocity follows the command with about this lag
MAX_SPEED, MAX_ACCELERATION = 0.6, 0.8    # the tracker's limits (skid_aerial_control/config/tracker.yaml)


def rotation(q):
    x, y, z, w = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def map_axes(q, v):
    """Body vector (forward, left, up) -> the axes of the odometry's map. q = x y z w."""
    R = rotation(q)
    return tuple(sum(R[i][k] * v[k] for k in range(3)) for i in range(3))


def turned(q, v):
    """Map vector -> the axes of the heading (yaw only), which the simulator's command uses."""
    R, (e, n, u) = rotation(q), v
    yaw = math.atan2(R[1][0], R[0][0])
    c, s = math.cos(yaw), math.sin(yaw)
    return c * e + s * n, -s * e + c * n, u


def heading_axes(q, v):
    return turned(q, map_axes(q, v))


def limited(v, limit):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x * limit / n for x in v) if n > limit else tuple(v)


class EarlyBraking:
    """The tracker's velocity and the path's acceleration, both in map axes -> the velocity to send, in map axes. One step per tick."""

    def __init__(self, lag_s=LAG_S):
        self.lag, self.sent, self.at = lag_s, (0.0, 0.0, 0.0), None
        self.path, self.quiet, self.bad = None, None, 0   # the numbers of the flown path, since when a = 0, accelerations left out

    def rest(self, t):
        """zero was sent at once: the next step starts from there"""
        self.sent, self.at = (0.0, 0.0, 0.0), t

    def step(self, t, v, a, tracking):
        if not all(math.isfinite(x) for x in a):
            self.bad += 1
            a = (0.0, 0.0, 0.0)
        a = limited(a, MAX_ACCELERATION) if tracking else (0.0, 0.0, 0.0)
        if self.at is not None and t <= self.at:
            return self.sent                                    # the same instant again: nothing may change
        dt = 0.02 if self.at is None else max(0.001, min(0.1, t - self.at))
        term = tuple(self.lag * x for x in a)
        whole = tuple(x + y for x, y in zip(v, term))
        want = limited(whole, MAX_SPEED)
        wish = tuple(x - y for x, y in zip(want, self.sent))
        change = limited(wish, MAX_ACCELERATION * dt)
        # inside the ball of the speed limit on both ends, so inside it between them
        self.sent, self.at = tuple(x + y for x, y in zip(self.sent, change)), t
        self.count(t, term, want != whole, change != wish)
        return self.sent

    def count(self, t, term, fast, sudden):
        size = math.sqrt(sum(x * x for x in term))
        if size > 0.0:
            self.quiet = None
            if self.path is None:
                self.path = dict(start=t, ticks=0, largest_term=0.0, limited_speed=0, limited_change=0)
        if self.path is not None and self.quiet is None:
            p = self.path
            p['ticks'] += 1
            p['largest_term'] = max(p['largest_term'], size)
            p['limited_speed'] += fast
            p['limited_change'] += sudden
            if size == 0.0:
                self.quiet = t

    def flown(self, t):
        """the numbers of a path that ended (no acceleration for 0.5 s), once; else None"""
        if self.path is None or self.quiet is None or t - self.quiet < 0.5:
            return None
        done, self.path = dict(self.path, end=self.quiet), None
        return done


class Logic:
    """No ROS here. times in seconds of the simulator."""

    def __init__(self, climb_m=1.8, settle_s=2.0, speed=0.5, odometry_age=0.6, command_age=0.3, near_m=0.5, lidar_z=0.15, early_braking=False):
        self.climb_m, self.settle, self.speed, self.odometry_age, self.command_age = climb_m, settle_s, speed, odometry_age, command_age
        self.near, self.lidar_z, self.setpoint = near_m, lidar_z, None
        self.phase, self.first, self.z0, self.odometry, self.command, self.mode = GROUND, None, None, None, None, ''
        self.braking = EarlyBraking() if early_braking else None

    def on_odometry(self, t, z, q):
        if self.first is None:
            self.first, self.z0 = t, z
        self.odometry = (t, z, q)

    def on_command(self, t, v, yaw_rate, a=(0.0, 0.0, 0.0)):
        self.command = (t, v, yaw_rate, a)                      # a: of the path, body axes, zero when none is flown

    def on_setpoint(self, t, z):
        self.setpoint = (t, z)    # body height the flight layer asks for

    def on_tracker(self, mode):
        self.mode = mode          # sent only when it changes

    def step(self, t):
        """(vx, vy, vz, yaw rate) in heading axes, or None for no command"""
        c = self.decide(t)
        if self.braking is None:
            return c
        if self.phase != FLY or not self.fresh(t):
            self.braking.rest(t)                                # zero, the climb or no command at all: sent as it is
            return c
        q, (_, v, yaw_rate, a) = self.odometry[2], self.command
        return turned(q, self.braking.step(t, map_axes(q, v), map_axes(q, a), self.mode == 'TRACKING')) + (yaw_rate,)

    def fresh(self, t):
        return self.odometry is not None and t - self.odometry[0] <= self.odometry_age and self.command is not None and t - self.command[0] <= self.command_age

    def decide(self, t):
        zero = (0.0, 0.0, 0.0, 0.0)
        if self.phase == GROUND:
            if self.first is None or t - self.first < self.settle:
                return None
            self.phase = CLIMB
        if t - self.odometry[0] > self.odometry_age:
            return zero
        if self.phase == CLIMB:
            missing = self.climb_m - (self.odometry[1] - self.z0)
            if missing > 0.05:
                return (0.0, 0.0, max(0.1, min(self.speed, missing)), 0.0)
            self.phase = HOLD
        if self.phase == HOLD and self.mode == 'TRACKING' and self.setpoint and t - self.setpoint[0] <= self.command_age and \
                abs(self.setpoint[1] - (self.odometry[1] - self.lidar_z)) < self.near:
            self.phase = FLY
        if self.phase == HOLD or self.command is None or t - self.command[0] > self.command_age:
            return zero
        return heading_axes(self.odometry[2], self.command[1]) + (self.command[2],)


def main():
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from skid_aerial_control.msg import BodyCommand
    from std_msgs.msg import String
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    rospy.init_node('drone_command')
    robot = rospy.get_param('~robot')
    early = bool(rospy.get_param('~early_braking', False))      # SKID_AERIAL_EARLY_BRAKING
    logic = Logic(climb_m=float(rospy.get_param('~climb_m', 1.8)), settle_s=float(rospy.get_param('~settle_s', 2.0)), early_braking=early)
    log = open(rospy.get_param('~log_dir') + '/%s_drone_command.jsonl' % robot, 'w')
    pub = rospy.Publisher('/%s/cmd_vel' % robot, Twist, queue_size=1)
    last = [None]
    # SKID_AERIAL_COMMAND_LOG, log only: every command as it was sent; v, a and sent in map axes, c as the simulator got it
    sent = open(rospy.get_param('~log_dir') + '/drone_command_sent.jsonl', 'w', buffering=1 << 16) if rospy.get_param('~sent_log', False) else None
    told = open(rospy.get_param('~log_dir') + '/%s_early_braking.jsonl' % robot, 'w') if early else None
    if early or sent:
        rospy.on_shutdown(lambda: [f.close() for f in (told, sent) if f])
    if early:
        rospy.loginfo('%s drone_command: early braking on, T %.1f s', robot, LAG_S)
        told.write(json.dumps(dict(event='early_braking_on', lag_s=LAG_S, max_speed=MAX_SPEED, max_acceleration=MAX_ACCELERATION)) + '\n')
        told.flush()

    def record(t, c):
        if early:
            path = logic.braking.flown(t)
            if path:
                told.write(json.dumps(dict(event='early_braking_path', left_out=logic.braking.bad, **{k: round(x, 3) for k, x in path.items()})) + '\n')
                told.flush()
        if sent and c is not None:
            row = dict(t=round(t, 3), phase=logic.phase, c=[round(x, 5) for x in c])
            if logic.phase == FLY and logic.command and logic.odometry:
                q, (_, v, _, a) = logic.odometry[2], logic.command
                v, a = map_axes(q, v), map_axes(q, a)
                out = logic.braking.sent if early else v if logic.fresh(t) else (0.0, 0.0, 0.0)
                row.update(v=[round(x, 5) for x in v], a=[round(x, 5) for x in a], sent=[round(x, 5) for x in out], tracking=logic.mode == 'TRACKING', fresh=logic.fresh(t))
            sent.write(json.dumps(row, separators=(',', ':')) + '\n')

    def odometry(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        logic.on_odometry(m.header.stamp.to_sec(), p.z, (q.x, q.y, q.z, q.w))

    def tick(_event):
        t = rospy.get_time()
        c = logic.step(t)
        if logic.phase != last[0]:
            last[0] = logic.phase
            z = logic.odometry[1] - logic.z0 if logic.odometry else 0.0
            log.write(json.dumps(dict(sim_s=t, phase=logic.phase, risen_m=round(z, 3))) + '\n')
            log.flush()
            rospy.loginfo('%s drone_command: %s at %.1f s, risen %.2f m by its odometry', robot, logic.phase, t, z)
        if c is not None:
            m = Twist()
            m.linear.x, m.linear.y, m.linear.z, m.angular.z = c
            pub.publish(m)
        if (early or sent) and not rospy.is_shutdown():
            record(t, c)
    rospy.Subscriber('/%s/state_estimation' % robot, Odometry, odometry, queue_size=5, tcp_nodelay=True)
    rospy.Subscriber('/%s/aerial/body_command' % robot, BodyCommand, lambda m: logic.on_command(
        m.header.stamp.to_sec(), (m.velocity.x, m.velocity.y, m.velocity.z), m.yaw_rate, (m.acceleration.x, m.acceleration.y, m.acceleration.z)),
                     queue_size=1, tcp_nodelay=True)
    rospy.Subscriber('/%s/aerial/setpoint' % robot, MultiDOFJointTrajectory,
                     lambda m: logic.on_setpoint(m.header.stamp.to_sec(), m.points[0].transforms[0].translation.z), queue_size=1, tcp_nodelay=True)
    rospy.Subscriber('/%s/aerial/tracker_status' % robot, String, lambda m: logic.on_tracker(m.data), queue_size=5)
    rospy.Timer(rospy.Duration(0.02), tick)
    rospy.spin()


if __name__ == '__main__':
    main()
