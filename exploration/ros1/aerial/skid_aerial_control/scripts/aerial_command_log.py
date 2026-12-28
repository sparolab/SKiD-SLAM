#!/usr/bin/env python3
"""Log only (SKID_AERIAL_COMMAND_LOG=on): what the flight node asks for and what the tracker commands, every message.

<robot>_aerial_commands.jsonl, one line per message, map or body axes as in the message, t: its stamp (simulated s)
  {"t", "k": "setpoint", "p", "v", "a", "yaw"}       aerial/setpoint, map axes
  {"t", "k": "command", "v", "a", "yaw_rate"}        aerial/body_command, body axes
Nothing is published and nobody reads the file during the run."""
import json
import math


def row(t, kind, **fields):
    return json.dumps(dict(t=round(t, 3), k=kind, **{k: [round(x, 5) for x in v] if isinstance(v, (tuple, list)) else round(v, 5)
                                                     for k, v in fields.items()}), separators=(',', ':')) + '\n'


def setpoint_row(m):
    p, q = m.points[0], m.points[0].transforms[0].rotation
    xyz = [(o.x, o.y, o.z) for o in (p.transforms[0].translation, p.velocities[0].linear, p.accelerations[0].linear)]
    return row(m.header.stamp.to_sec(), 'setpoint', p=xyz[0], v=xyz[1], a=xyz[2],
               yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def command_row(m):
    return row(m.header.stamp.to_sec(), 'command', v=(m.velocity.x, m.velocity.y, m.velocity.z),
               a=(m.acceleration.x, m.acceleration.y, m.acceleration.z), yaw_rate=m.yaw_rate)


def main():
    import threading

    import rospy
    from skid_aerial_control.msg import BodyCommand
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    rospy.init_node('aerial_command_log')
    out, lock = open(rospy.get_param('~log_path'), 'a', buffering=1 << 16), threading.Lock()

    def write(line):
        with lock:
            if not out.closed:
                out.write(line)

    def close():
        with lock:
            out.close()
    rospy.Subscriber('aerial/setpoint', MultiDOFJointTrajectory, lambda m: m.points and write(setpoint_row(m)), queue_size=200)
    rospy.Subscriber('aerial/body_command', BodyCommand, lambda m: write(command_row(m)), queue_size=200)
    rospy.on_shutdown(close)
    rospy.loginfo('aerial_command_log: set-points and commands of the drone go to %s', out.name)
    rospy.spin()


if __name__ == '__main__':
    main()
