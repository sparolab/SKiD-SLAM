#!/usr/bin/env python3
"""Commanded twist next to the measured base twist of one legged robot (logging only; SKID_TBAI_TWIST_LOG=<file>).

Params: ~robot, ~file, ~rate_hz (5)
In:  /<robot>/cmd_vel (the navigation's command), /<robot>/tbai/cmd_vel (what tbai_supervisor passes on),
     /gazebo/model_states (the base twist; the same simulator state tbai's ground-truth estimator reads)
Out: one JSON line per 1/rate_hz: sim_s; cmd [vx, vy, wz] and its age; tbai [vx, vy, wz] and its age; base [vx, vy, wz]
     in the base's heading frame (yaw only); base pose [x, y, z, yaw] (world).
     Zero-command source (logging only, ~zero_source true by default): when /<robot>/cmd_vel turns to zero from a
     command that was not zero, and every zero_hold_s while it stays zero, one line
       {"event": "cmd_zero", "sim_s", "robot", "phase": "onset"|"held", "held_s", "cmd_callerid",
        "stamped": [vx, vy, wz], "stamped_callerid", "stamped_age_s", "stop", "stop_callerid", "stop_age_s",
        "speed", "speed_callerid", "speed_age_s", "path_pts", "path_len_m", "path_end_m", "path_age_s",
        "path_callerid", "tbai_state", "branch"}
     callerid = the node that published the message (ROS connection header). stamped = the path follower's
     /<robot>/cmd_vel_stamped (or the look-around topic) that cmd_vel_bridge turns into cmd_vel; stop / speed =
     /<robot>/final_stop / final_speed; path = /<robot>/path_internal (ART's adapter or the local planner); its end
     distance from the robot is path_end_m. branch names the zero's source as far as these inputs show it:
       other_publisher:<callerid>   cmd_vel came from a node other than cmd_vel_bridge
       bridge_scaled                the bridge got a command that was not zero
       pathFollower:final_stop>=2 | final_stop==1 | final_speed_0 | no_path | path_le_1pt | path_end_within_<thr>m |
       path_stale_<age>s | internal   (internal: none of these; the follower's own stop timer or heading rule)
     The same line also goes to rosout (warn, at most one per zero_hold_s).
"""
import json
import math

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float32, Int8, String


def caller(m):
    return getattr(m, '_connection_header', {}).get('callerid', '?')


def is_zero(t):
    return max(abs(t.linear.x), abs(t.linear.y), abs(t.angular.z)) <= 1e-6


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Log:
    def __init__(self):
        self.robot = rospy.get_param('~robot', rospy.get_namespace().strip('/'))
        self.f = open(rospy.get_param('~file'), 'a')
        self.cmd = self.tbai = self.base = None
        rospy.Subscriber('/%s/cmd_vel' % self.robot, Twist, lambda m: setattr(self, 'cmd', (rospy.get_time(), m)),
                         queue_size=2)
        rospy.Subscriber('/%s/tbai/cmd_vel' % self.robot, Twist, lambda m: setattr(self, 'tbai', (rospy.get_time(), m)),
                         queue_size=2)
        rospy.Subscriber('/gazebo/model_states', ModelStates, self.on_states, queue_size=1)
        if rospy.get_param('~zero_source', True):
            self.zero_hold = float(rospy.get_param('~zero_hold_s', 5.0))
            self.stop_dis = float(rospy.get_param('/%s/pathFollower/stopDisThre' % self.robot, 0.2))
            self.inputs, self.zero_since, self.zero_logged, self.pose = {}, None, -1e9, None
            self.cmd_nonzero = False
            rospy.Subscriber('/%s/cmd_vel' % self.robot, Twist, self.on_cmd_zero, queue_size=10)
            for name, topic, typ in (('stamped', 'cmd_vel_stamped', TwistStamped),
                                     ('stamped', 'cmd_vel_stamped_look_around', TwistStamped),
                                     ('stop', 'final_stop', Int8), ('speed', 'final_speed', Float32),
                                     ('path', 'path_internal', Path), ('tbai_state', 'tbai/status', String)):
                rospy.Subscriber('/%s/%s' % (self.robot, topic), typ,
                                 lambda m, n=name: self.inputs.__setitem__(n, (rospy.get_time(), m)), queue_size=5)
        rospy.Timer(rospy.Duration(1.0 / float(rospy.get_param('~rate_hz', 5.0))), self.tick)

    def on_states(self, msg):
        try:
            i = msg.name.index(self.robot)
        except ValueError:
            return
        self.base = (msg.pose[i], msg.twist[i])

    def on_cmd_zero(self, m):
        now = rospy.get_time()
        if not is_zero(m):
            self.cmd_nonzero, self.zero_since = True, None
            return
        if self.zero_since is None:
            if not self.cmd_nonzero:
                return  # zero from the start (standing up): not a stop
            self.zero_since = now
            phase = 'onset'
        elif now - self.zero_logged >= self.zero_hold:
            phase = 'held'
        else:
            return
        self.zero_logged = now
        d = {'event': 'cmd_zero', 'sim_s': round(now, 2), 'robot': self.robot, 'phase': phase,
             'held_s': round(now - self.zero_since, 2), 'cmd_callerid': caller(m)}
        def age(k):
            return round(now - self.inputs[k][0], 2) if k in self.inputs else None
        st = self.inputs.get('stamped')
        if st:
            t = st[1].twist
            d.update(stamped=[round(t.linear.x, 3), round(t.linear.y, 3), round(t.angular.z, 3)],
                     stamped_callerid=caller(st[1]), stamped_age_s=age('stamped'))
        for k in ('stop', 'speed'):
            if k in self.inputs:
                d.update({k: round(float(self.inputs[k][1].data), 3), k + '_callerid': caller(self.inputs[k][1]),
                          k + '_age_s': age(k)})
        p = self.inputs.get('path')
        if p:
            ps = p[1].poses
            d.update(path_pts=len(ps), path_callerid=caller(p[1]), path_age_s=age('path'),
                     path_len_m=round(sum(math.hypot(b.pose.position.x - a.pose.position.x,
                                                     b.pose.position.y - a.pose.position.y)
                                          for a, b in zip(ps, ps[1:])), 2),
                     # the follower's path is in the vehicle frame at the time it came: the end's distance
                     path_end_m=round(math.hypot(ps[-1].pose.position.x, ps[-1].pose.position.y), 2) if ps else None)
        if 'tbai_state' in self.inputs:
            d['tbai_state'] = self.inputs['tbai_state'][1].data
        d['branch'] = self.branch(d)
        line = json.dumps(d)
        self.f.write(line + '\n')
        self.f.flush()
        rospy.logwarn('twist_log %s', line)

    def branch(self, d):
        if 'bridge' not in d['cmd_callerid']:
            return 'other_publisher:' + d['cmd_callerid']
        if 'stamped' not in d:
            return 'bridge_no_input'
        if max(abs(v) for v in d['stamped']) > 1e-6:
            return 'bridge_scaled'
        if d.get('stop') is not None and d['stop'] >= 2:
            return 'pathFollower:final_stop>=2'
        if d.get('stop') is not None and d['stop'] >= 1:
            return 'pathFollower:final_stop==1'
        if d.get('speed') is not None and abs(d['speed']) < 1e-3:
            return 'pathFollower:final_speed_0'
        if 'path_pts' not in d:
            return 'pathFollower:no_path'
        if d['path_pts'] <= 1:
            return 'pathFollower:path_le_1pt'
        if d['path_end_m'] is not None and d['path_end_m'] <= self.stop_dis:
            return 'pathFollower:path_end_within_%gm' % self.stop_dis
        if d['path_age_s'] is not None and d['path_age_s'] > 2.0:
            return 'pathFollower:path_stale_%gs' % d['path_age_s']
        return 'pathFollower:internal'

    def tick(self, _):
        now = rospy.get_time()
        d = {'sim_s': round(now, 2)}
        for k in ('cmd', 'tbai'):
            v = getattr(self, k)
            if v:
                d[k] = [round(v[1].linear.x, 3), round(v[1].linear.y, 3), round(v[1].angular.z, 3)]
                d[k + '_age_s'] = round(now - v[0], 2)
        if self.base:
            p, t = self.base
            y = yaw_of(p.orientation)
            c, s = math.cos(y), math.sin(y)
            vx, vy = t.linear.x, t.linear.y
            d['base'] = [round(c * vx + s * vy, 3), round(-s * vx + c * vy, 3), round(t.angular.z, 3)]
            d['pose'] = [round(p.position.x, 3), round(p.position.y, 3), round(p.position.z, 3), round(y, 3)]
        self.f.write(json.dumps(d) + '\n')
        self.f.flush()


if __name__ == '__main__':
    rospy.init_node('twist_log')
    Log()
    rospy.spin()
