#!/usr/bin/env python3
"""Start-up look-around of a walking robot whose LiDAR looks forward only (SKID_ANYMAL_START_LOOK_AROUND=on, default off = the
behaviour before; robot.launch starts it for the ANYmal C and D with the Avia, not for a robot that sees all round).

The ANYmal carries the forward Livox Avia (about 70 degrees across) with its sensor 1 m above the ground: at the
start it has seen almost nothing around it, and a planner that starts then dithers (GBPlanner 3 formed graphs of 1 to 3
vertices and paths below 1 m for about 100 s). This node turns the robot once in place before any planner may move
it. It is a platform initialisation, below every planner (TARE, GBPlanner 3 / CUTE, HEHA), not part of a method:

  1. Until the fleet controller first releases the robot (/<robot>/start_exploration true) and ~delay_s after it,
     every velocity command of the path follower is replaced by a stop (the robot stands; nothing it plans moves it).
  2. Then it turns in place at ~yaw_rate (the path follower's own in-place limit, 20 deg/s) until the odometry has
     turned ~turn_deg (360), or ~timeout_s has passed.
  3. Then it releases: the path follower's commands pass unchanged, and the planner's start signal
     (/<robot>/start_exploration_look_around, what TARE and the GBPlanner bridge read in place of start_exploration)
     follows the controller's start_exploration from then on. Before it, that signal is false.

So the planners start after the turn, with the scans of the turn in their maps; GBPlanner's start_forward_m then runs
as before. A planner that does not wait for a start signal (HEHA) plans during the turn, and its waypoints are
followed after it. Events: <log_dir>/<robot>_start_look_around.jsonl (start_look_around, start_look_around_done).

  in:  /<robot>/start_exploration (std_msgs/Bool), /<robot>/state_estimation (nav_msgs/Odometry),
       /<robot>/cmd_vel_stamped (geometry_msgs/TwistStamped, the path follower's command)
  out: /<robot>/cmd_vel_stamped_look_around (geometry_msgs/TwistStamped, to the velocity bridge),
       /<robot>/start_exploration_look_around (std_msgs/Bool, latched)
"""
import json
import math
import os


class LookAround:
    """The look-around without ROS. Times in s, angles in rad."""

    WAITING, DELAY, TURNING, DONE = 'waiting', 'delay', 'turning', 'done'

    def __init__(self, yaw_rate=0.35, turn_rad=2.0 * math.pi, delay_s=5.0, timeout_s=60.0, tolerance_rad=0.05):
        if yaw_rate <= 0.0 or turn_rad <= 0.0 or delay_s < 0.0 or timeout_s <= 0.0:
            raise ValueError('yaw_rate, turn and timeout must be positive, delay non-negative')
        self.yaw_rate, self.turn, self.delay, self.timeout = yaw_rate, turn_rad, delay_s, timeout_s
        self.tolerance = tolerance_rad
        self.state = self.WAITING
        self.started = None          # time the turn began
        self.released_at = None      # time of the controller's first release
        self.turned = 0.0            # rad turned so far (signed, in the turn's direction)
        self.last_yaw = None
        self.timed_out = False

    def on_start(self, value, now):
        """The controller's start_exploration."""
        if value and self.state == self.WAITING:
            self.state, self.released_at = self.DELAY, now

    def on_yaw(self, yaw):
        if self.state == self.TURNING and self.last_yaw is not None:
            d = math.atan2(math.sin(yaw - self.last_yaw), math.cos(yaw - self.last_yaw))
            self.turned += d
        self.last_yaw = yaw

    def step(self, now):
        """Advance; returns the event that happened now ('start', 'done') or None."""
        if self.state == self.DELAY and now - self.released_at >= self.delay:
            self.state, self.started, self.turned = self.TURNING, now, 0.0
            return 'start'
        if self.state == self.TURNING:
            if self.turned >= self.turn - self.tolerance:
                self.state = self.DONE
                return 'done'
            if now - self.started > self.timeout:
                self.state, self.timed_out = self.DONE, True
                return 'done'
        return None

    @property
    def done(self):
        return self.state == self.DONE

    def yaw_command(self):
        """The yaw rate to command now: the turn's while turning, 0 before it, None after it (pass through)."""
        if self.state == self.DONE:
            return None
        return self.yaw_rate if self.state == self.TURNING else 0.0

    def start_signal(self, controller_start):
        return bool(controller_start) and self.done


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Node:
    def __init__(self):
        import rospy
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool
        self.rospy, self.TwistStamped, self.Bool = rospy, TwistStamped, Bool
        self.robot = rospy.get_param('~robot')
        ns = '/' + self.robot
        self.core = LookAround(yaw_rate=float(rospy.get_param('~yaw_rate', 0.35)),
                               turn_rad=math.radians(float(rospy.get_param('~turn_deg', 360.0))),
                               delay_s=float(rospy.get_param('~delay_s', 5.0)),
                               timeout_s=float(rospy.get_param('~timeout_s', 60.0)))
        self.controller_start = False
        log_dir = rospy.get_param('~log_dir', '')
        self.log = open(os.path.join(log_dir, self.robot + '_start_look_around.jsonl'), 'a') if log_dir else None
        self.cmd = rospy.Publisher(ns + '/cmd_vel_stamped_look_around', TwistStamped, queue_size=5)
        self.start = rospy.Publisher(ns + '/start_exploration_look_around', Bool, queue_size=1, latch=True)
        self.start.publish(Bool(data=False))
        rospy.Subscriber(ns + '/start_exploration', Bool, self.on_start, queue_size=5)
        rospy.Subscriber(ns + '/state_estimation', Odometry, self.on_odom, queue_size=20)
        rospy.Subscriber(ns + '/cmd_vel_stamped', TwistStamped, self.on_cmd, queue_size=5)
        rospy.Timer(rospy.Duration(1.0 / float(rospy.get_param('~rate_hz', 20.0))), self.on_timer)

    def event(self, name, **fields):
        fields.update(event=name, robot=self.robot, stamp=round(self.rospy.Time.now().to_sec(), 3))
        self.rospy.loginfo('%s %s', self.robot, json.dumps(fields))
        if self.log:
            self.log.write(json.dumps(fields) + '\n')
            self.log.flush()

    def on_start(self, m):
        self.controller_start = bool(m.data)
        self.core.on_start(m.data, self.rospy.Time.now().to_sec())
        if self.core.done:
            self.start.publish(self.Bool(data=self.core.start_signal(self.controller_start)))

    def on_odom(self, m):
        self.core.on_yaw(yaw_of(m.pose.pose.orientation))

    def on_cmd(self, m):
        rate = self.core.yaw_command()
        if rate is None:
            self.cmd.publish(m)
        elif self.core.state != LookAround.TURNING:    # before the turn: the follower's command becomes a stop
            self.cmd.publish(self.twist(0.0, m.header))

    def twist(self, rate, header=None):
        t = self.TwistStamped()
        if header is not None:
            t.header = header
        else:
            t.header.stamp = self.rospy.Time.now()
        t.twist.angular.z = rate
        return t

    def on_timer(self, _):
        now = self.rospy.Time.now().to_sec()
        happened = self.core.step(now)
        if happened == 'start':
            self.event('start_look_around', yaw_rate=self.core.yaw_rate, turn_deg=round(math.degrees(self.core.turn), 1))
        elif happened == 'done':
            self.cmd.publish(self.twist(0.0))
            self.event('start_look_around_done', turned_deg=round(math.degrees(self.core.turned), 1),
                       duration_s=round(now - self.core.started, 2), timed_out=self.core.timed_out)
            self.start.publish(self.Bool(data=self.core.start_signal(self.controller_start)))
        if self.core.state == LookAround.TURNING:
            self.cmd.publish(self.twist(self.core.yaw_rate))


if __name__ == '__main__':
    import rospy
    rospy.init_node('start_look_around')
    Node()
    rospy.spin()
