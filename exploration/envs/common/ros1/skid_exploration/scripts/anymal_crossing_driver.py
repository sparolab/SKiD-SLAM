#!/usr/bin/env python3
"""Crossing test driver (test/anymal_crossing.launch): walks the simulated ANYmal C along given lines and counts falls.

~lines   "NAME,x,y,z_ground,yaw_deg,length_m[,passes[,first]];..." (world frame; first: number of the first pass,
         to continue a line's start table in a second test)
~passes  passes per line, ~speed commanded forward speed (m/s), ~yaw_rate see the launch file, ~out result file.
~via_bridge  true: the command goes as a TwistStamped to /<robot>/cross/cmd_vel_stamped, for the experiments' own
         cmd_vel_bridge node (twist_stamped_to_twist) started by the launch file, and the model's pose is published
         as /<robot>/cross/odom for its slow-down on measured roll; false: the command goes to the gait directly.
~vary    true: pass k starts SIDE[k % 10] m beside the start of the line and heads TURN[k % 10] degrees off its
         direction (pass 0 is the line itself), so that the passes are not repeats of one trajectory; the same
         table for every setting, so settings are compared on the same starts.

One pass: the model is set upright on the start of the line (Gazebo set_model_state), stands 3 s, then walks with
the commanded speed and a heading hold (yaw command 1.0 x heading error, limited to 0.2 rad/s) until it has covered
the length along the line, has fallen (roll or pitch beyond 45 degrees) or 2.5 x the nominal time has passed.
Written per pass: result, time and distance to the end, largest roll and pitch, drift across the line, largest
joint efforts per joint kind and the share of samples within 1 N m of the effort limit; plus a 10 Hz trace."""
import json
import math
import sys

import rospy
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import Pose, Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String

S = dict(pose=None, twist=None, effort={}, sat=0, n=0, odom=None, odom_t=0.0, speed_sum=0.0, speed_n=0, tbai='', tbai_falls=0)
SIDE = [0.0, 0.2, -0.2, 0.35, -0.35, 0.1, -0.1, 0.3, -0.3, 0.15]       # m to the left of the line
TURN = [0.0, 4.0, -4.0, -6.0, 6.0, 2.0, -2.0, 8.0, -8.0, 0.0]          # degrees to the left of its direction
EFFORT_LIMIT = 80.0


def rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def on_states(msg, robot):
    if robot in msg.name:
        i = msg.name.index(robot)
        p = msg.pose[i]
        S['pose'] = (p.position.x, p.position.y, p.position.z) + rpy(p.orientation)
        now = rospy.get_time()
        if S['odom'] is not None and now - S['odom_t'] >= 0.02:
            S['odom_t'] = now
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.pose.pose = rospy.Time.now(), 'world', p
            S['odom'].publish(o)


def on_cmd(msg):
    S['speed_sum'] += msg.linear.x
    S['speed_n'] += 1


def on_joints(msg):
    for name, e in zip(msg.name, msg.effort):
        kind = name.split('_')[-1]
        S['effort'][kind] = max(S['effort'].get(kind, 0.0), abs(e))
        S['n'] += 1
        if abs(e) >= EFFORT_LIMIT - 1.0:
            S['sat'] += 1


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main():
    rospy.init_node('anymal_crossing_driver')
    robot = rospy.get_param('~robot', 'robot1')
    lines = []
    for item in str(rospy.get_param('~lines')).split(';'):
        f = item.split(',')
        if len(f) in (6, 7, 8):
            lines.append((f[0], float(f[1]), float(f[2]), float(f[3]), math.radians(float(f[4])), float(f[5]),
                          int(f[6]) if len(f) >= 7 else None, int(f[7]) if len(f) == 8 else 0))
    passes, speed = int(rospy.get_param('~passes', 10)), float(rospy.get_param('~speed', 0.3))
    vary = bool(rospy.get_param('~vary', True))
    wiggle = float(rospy.get_param('~yaw_rate', 0.0))
    out = open(rospy.get_param('~out'), 'a')

    def write(**row):
        out.write(json.dumps(row) + '\n')
        out.flush()

    rospy.Subscriber('/gazebo/model_states', ModelStates, on_states, robot, queue_size=1)
    rospy.Subscriber('/%s/joint_states' % robot, JointState, on_joints, queue_size=5)
    # controller tbai: its supervisor sets the robot upright on a line (it cannot be moved while it walks) and reports
    # when it walks again; a fall is also what the supervisor calls one (tbai left its whole-body controller)
    tbai = rospy.get_param('~controller', 'champ') == 'tbai'
    if tbai:
        tbai_place = rospy.Publisher('/%s/tbai/place' % robot, Pose, queue_size=1)

        def on_status(msg):
            S['tbai'] = msg.data
            S['tbai_falls'] += msg.data == 'fall'
        rospy.Subscriber('/%s/tbai/status' % robot, String, on_status, queue_size=20)
    via_bridge = bool(rospy.get_param('~via_bridge', False))
    if via_bridge:
        cmd = rospy.Publisher('/%s/cross/cmd_vel_stamped' % robot, TwistStamped, queue_size=2)
        S['odom'] = rospy.Publisher('/%s/cross/odom' % robot, Odometry, queue_size=2)
    else:
        cmd = rospy.Publisher('/%s/cmd_vel' % robot, Twist, queue_size=2)
    rospy.Subscriber('/%s/cmd_vel' % robot, Twist, on_cmd, queue_size=5)

    def send(v, w):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        if via_bridge:
            ts = TwistStamped()
            ts.header.stamp, ts.twist = rospy.Time.now(), t
            cmd.publish(ts)
        else:
            cmd.publish(t)
    rospy.wait_for_service('/gazebo/set_model_state')
    place = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
    rate = rospy.Rate(20)

    def hold(seconds, v=0.0, w=0.0):
        end = rospy.get_time() + seconds
        while not rospy.is_shutdown() and rospy.get_time() < end:
            send(v, w)
            rate.sleep()

    def put(x, y, z, yaw):
        m = ModelState()
        m.model_name, m.reference_frame = robot, 'world'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z + 0.50
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if not tbai:
            place(m)
            return
        m.pose.position.z = z                      # the supervisor takes the ground height
        while not rospy.is_shutdown() and S['tbai'] not in ('standing', 'walking'):      # start-up or a recovery in progress
            rate.sleep()
        tbai_place.publish(m.pose)
        end = rospy.get_time() + 5.0
        while not rospy.is_shutdown() and S['tbai'] in ('standing', 'walking') and rospy.get_time() < end:
            rate.sleep()
        while not rospy.is_shutdown() and S['tbai'] not in ('standing', 'walking'):
            rate.sleep()

    # the robot is spawned with straight legs; wait until it stands at its walking height and is still
    while not rospy.is_shutdown() and (S['pose'] is None or not S['effort']):
        rate.sleep()
    while tbai and not rospy.is_shutdown() and S['tbai'] not in ('standing', 'walking'):
        rate.sleep()
    hold(6.0)
    write(event='ready', controller='tbai' if tbai else 'champ', t=rospy.get_time(), pose=[round(v, 3) for v in S['pose']], lines=[l[0] for l in lines], passes=passes,
          speed=speed, yaw_rate=wiggle, vary=vary, gait=rospy.get_param('/%s/gait' % robot, {}),
          gains=rospy.get_param('/%s/joint_group_position_controller/gains/LF_HAA' % robot, {}))

    for name, xl, yl, z0, yawl, length, own, first in lines:
        for k in range(first, first + (own or passes)):
            if rospy.is_shutdown():
                return
            side, turn = (SIDE[k % 10], math.radians(TURN[k % 10])) if vary else (0.0, 0.0)
            x0, y0, yaw0 = xl - side * math.sin(yawl), yl + side * math.cos(yawl), yawl + turn
            c, s = math.cos(yaw0), math.sin(yaw0)
            for _ in range(4):
                put(x0, y0, z0, yaw0)
                hold(3.0)
                p = S['pose']
                if abs(p[3]) < math.radians(12) and abs(p[4]) < math.radians(12) and math.hypot(p[0] - x0, p[1] - y0) < 0.5:
                    break
            S['effort'], S['sat'], S['n'], S['speed_sum'], S['speed_n'] = {}, 0, 0, 0.0, 0
            t0 = rospy.get_time()
            stand = S['pose']
            falls0 = S['tbai_falls']
            result, max_roll, max_pitch, side_max, trace, n = 'timeout', 0.0, 0.0, 0.0, [], 0
            along = 0.0
            while not rospy.is_shutdown():
                t = rospy.get_time() - t0
                p = S['pose']
                dx, dy = p[0] - x0, p[1] - y0
                along, across = dx * c + dy * s, -dx * s + dy * c            # across: to the left positive
                roll, pitch = math.degrees(p[3]), math.degrees(p[4])
                if abs(roll) > abs(max_roll):
                    max_roll = roll
                if abs(pitch) > abs(max_pitch):
                    max_pitch = pitch
                if abs(across) > abs(side_max):
                    side_max = across
                if n % 2 == 0:
                    trace.append([round(t, 2), round(p[0], 3), round(p[1], 3), round(p[2], 3), round(roll, 1), round(pitch, 1),
                                  round(math.degrees(p[5]), 1)])
                n += 1
                if abs(roll) > 45.0 or abs(pitch) > 45.0 or S['tbai_falls'] > falls0:
                    result = 'fall'
                    break
                if along >= length:
                    result = 'ok'
                    break
                if t > 2.5 * length / max(speed, 0.05):
                    break
                w = max(-0.2, min(0.2, 1.0 * wrap(yaw0 - p[5])))
                if wiggle > 0.0:
                    w += wiggle if int(t / 2.0) % 2 == 0 else -wiggle
                send(speed, w)
                rate.sleep()
            p = S['pose']
            write(event='pass', line=name, k=k, side=side, turn=round(math.degrees(turn), 1), result=result, t=round(rospy.get_time() - t0, 2), along=round(along, 2),
                  across=round(-(p[0] - x0) * s + (p[1] - y0) * c, 2), across_max=round(side_max, 2), max_roll=round(max_roll, 1),
                  max_pitch=round(max_pitch, 1), stand=[round(v, 3) for v in stand],
                  effort={kk: round(v, 1) for kk, v in sorted(S['effort'].items())},
                  at_limit=round(S['sat'] / max(S['n'], 1), 4),
                  cmd_speed=round(S['speed_sum'] / max(S['speed_n'], 1), 3), trace=trace)
            hold(1.0)
    write(event='done', t=rospy.get_time())
    hold(0.5)


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        sys.exit(0)
