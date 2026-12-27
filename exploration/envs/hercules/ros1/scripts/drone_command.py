#!/usr/bin/env python3
"""The flight tracker's velocity commands -> /<robot>/cmd_vel of the simulator, and the take-off.

On the campus the drone starts in the air and an actuator plugin follows /<robot>/aerial/body_command. Here it stands on the ground, and
the flight layer plans only from a body volume it has seen free, at least 0.8 m above ground. So this node climbs once, straight up, as
soon as the drone's own odometry has run for a moment, and then passes the tracker's commands on. Input is the drone's own odometry
(state_estimation), never ground truth.

  ground   no command (the motors start at the first one), so the start check of the odometry sees a still robot
  climb    from ~settle_s after the first odometry: up, at most 0.5 m/s, until the odometry says ~climb_m
  hold     zero velocity (the simulator then keeps the place) until the tracker is TRACKING a setpoint of the flight layer that lies at the
           drone's own height (~near_m): before its first goal the flight layer holds the place where it first saw the drone, on the
           ground, and the tracker would fly down to it
  fly      the tracker's velocity and yaw rate; zero when they are older than 0.3 s
Odometry older than 0.6 s: zero velocity in every phase (the tracker's own limit)."""
import json
import math

GROUND, CLIMB, HOLD, FLY = 'ground', 'climb', 'hold', 'fly'


def heading_axes(q, v):
    """Body velocity (forward, left, up) -> the axes of the heading (yaw only), which the simulator's command uses. q = x y z w."""
    x, y, z, w = q
    R = ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
         (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
         (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
    e, n, u = (sum(R[i][k] * v[k] for k in range(3)) for i in range(3))
    yaw = math.atan2(R[1][0], R[0][0])
    c, s = math.cos(yaw), math.sin(yaw)
    return c * e + s * n, -s * e + c * n, u


class Logic:
    """No ROS here. times in seconds of the simulator."""

    def __init__(self, climb_m=1.8, settle_s=2.0, speed=0.5, odometry_age=0.6, command_age=0.3, near_m=0.5, lidar_z=0.15):
        self.climb_m, self.settle, self.speed, self.odometry_age, self.command_age = climb_m, settle_s, speed, odometry_age, command_age
        self.near, self.lidar_z, self.setpoint = near_m, lidar_z, None
        self.phase, self.first, self.z0, self.odometry, self.command, self.mode = GROUND, None, None, None, None, ''

    def on_odometry(self, t, z, q):
        if self.first is None:
            self.first, self.z0 = t, z
        self.odometry = (t, z, q)

    def on_command(self, t, v, yaw_rate):
        self.command = (t, v, yaw_rate)

    def on_setpoint(self, t, z):
        self.setpoint = (t, z)    # body height the flight layer asks for

    def on_tracker(self, mode):
        self.mode = mode          # sent only when it changes

    def step(self, t):
        """(vx, vy, vz, yaw rate) in heading axes, or None for no command"""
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
    logic = Logic(climb_m=float(rospy.get_param('~climb_m', 1.8)), settle_s=float(rospy.get_param('~settle_s', 2.0)))
    log = open(rospy.get_param('~log_dir') + '/%s_drone_command.jsonl' % robot, 'w')
    pub = rospy.Publisher('/%s/cmd_vel' % robot, Twist, queue_size=1)
    last = [None]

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
    rospy.Subscriber('/%s/state_estimation' % robot, Odometry, odometry, queue_size=5, tcp_nodelay=True)
    rospy.Subscriber('/%s/aerial/body_command' % robot, BodyCommand, lambda m: logic.on_command(m.header.stamp.to_sec(), (m.velocity.x, m.velocity.y, m.velocity.z), m.yaw_rate),
                     queue_size=1, tcp_nodelay=True)
    rospy.Subscriber('/%s/aerial/setpoint' % robot, MultiDOFJointTrajectory,
                     lambda m: logic.on_setpoint(m.header.stamp.to_sec(), m.points[0].transforms[0].translation.z), queue_size=1, tcp_nodelay=True)
    rospy.Subscriber('/%s/aerial/tracker_status' % robot, String, lambda m: logic.on_tracker(m.data), queue_size=5)
    rospy.Timer(rospy.Duration(0.02), tick)
    rospy.spin()


if __name__ == '__main__':
    main()
