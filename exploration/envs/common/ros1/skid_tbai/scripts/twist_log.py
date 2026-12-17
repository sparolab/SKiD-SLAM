#!/usr/bin/env python3
"""Commanded twist next to the measured base twist of one legged robot (logging only; SKID_TBAI_TWIST_LOG=<file>).

Params: ~robot, ~file, ~rate_hz (5)
In:  /<robot>/cmd_vel (the navigation's command), /<robot>/tbai/cmd_vel (what tbai_supervisor passes on),
     /gazebo/model_states (the base twist; the same simulator state tbai's ground-truth estimator reads)
Out: one JSON line per 1/rate_hz: sim_s; cmd [vx, vy, wz] and its age; tbai [vx, vy, wz] and its age; base [vx, vy, wz]
     in the base's heading frame (yaw only); base pose [x, y, z, yaw] (world).
"""
import json
import math

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist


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
        rospy.Timer(rospy.Duration(1.0 / float(rospy.get_param('~rate_hz', 5.0))), self.tick)

    def on_states(self, msg):
        try:
            i = msg.name.index(self.robot)
        except ValueError:
            return
        self.base = (msg.pose[i], msg.twist[i])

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
